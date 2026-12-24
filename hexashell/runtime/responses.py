"""Translate HexaShell turns and OpenAI Responses items without inspecting encrypted reasoning."""

from __future__ import annotations

import json
from typing import Any


def _content(content) -> list[dict]:
    if isinstance(content, str):
        return [{"type": "input_text", "text": content}]
    parts = []
    for part in content or ():
        if part["type"] in ("image_url", "input_image"):
            image = part["image_url"]
            if isinstance(image, str):
                image = {"url": image, "detail": part.get("detail")}
            parts.append({"type": "input_image", "image_url": image["url"],
                          **({"detail": image["detail"]} if image.get("detail") else {})})
        else:
            parts.append({"type": "input_text", "text": part["text"]})
    return parts


def request(messages: list[dict], tools: list[dict], tool_choice: str, *, preserve: bool,
            system_role: str) -> dict:
    """Replay each native output in place, followed by that turn's results and pictures."""
    items, instructions = [], []
    for message in messages:
        role, content = message["role"], message.get("content")
        if role == "system" and system_role == "system":
            instructions.extend(part["text"] for part in _content(content) if part.get("text"))
        elif role == "assistant":
            output = message.get("_responses_output")
            if preserve and output:
                items.extend(output)
                continue
            # Chat histories, edited turns and partial executions have no reusable native output.
            if content:
                items.append({"type": "message", "role": role, "content": content})
            for call in message.get("tool_calls") or ():
                fn = call["function"]
                args = fn.get("arguments")
                items.append({"type": "function_call", "call_id": call["id"], "name": fn["name"],
                              "arguments": args if isinstance(args, str) else json.dumps(args or {})})
        elif role == "tool":
            items.append({"type": "function_call_output", "call_id": message["tool_call_id"],
                          "output": content or ""})
        else:
            items.append({"type": "message", "role": system_role if role == "system" else role,
                          "content": _content(content)})
    body: dict[str, Any] = {"input": items, "store": False}
    if instructions:
        body["instructions"] = "\n\n".join(instructions)
    if preserve:
        body["include"] = ["reasoning.encrypted_content"]
    if tools:
        # Keep optional fields optional, as in Chat. Explicit tool settings take precedence.
        body["tools"] = [{"type": "function", "strict": False, **t["function"]}
                         if "function" in t else t for t in tools]
        body["tool_choice"] = tool_choice
    return body


def _failure(error) -> tuple:
    if not isinstance(error, dict):
        error = {"message": str(error)}
    problem = json.dumps(error, ensure_ascii=False)[:500]
    code = error.get("code") or error.get("type")
    if code in ("invalid_request_error", "context_length_exceeded", "invalid_encrypted_content",
                "unsupported_parameter", "invalid_value"):
        status = 400
    elif code in ("rate_limit_exceeded", "rate_limit_error"):
        status = 429
    elif any(word in problem.lower() for word in ("billing", "balance", "credit", "quota")):
        status = 403
    else:
        status = 0
    return status, None, problem


def answer(response: dict, *, preserve: bool) -> tuple:
    """Use the same authoritative output for execution and history in JSON and SSE replies."""
    status = response.get("status")
    if response.get("error") or status in ("failed", "cancelled"):
        return _failure(response.get("error") or {"message": status})
    output = response.get("output")
    if status == "incomplete" and output is None:
        output = []
    if not isinstance(output, list) or status not in (None, "completed", "incomplete"):
        return 0, None, "missing or unfinished Responses output"
    text, calls, summaries = [], [], []
    for item in output:
        if not isinstance(item, dict):
            return 0, None, "invalid Responses output item"
        kind = item.get("type")
        if kind == "message":
            for part in item.get("content") or ():
                text.append(part.get("text") or part.get("refusal") or "")
        elif kind == "function_call":
            if not item.get("call_id"):
                return 0, None, "Responses function call without a call_id"
            calls.append({"id": item["call_id"], "type": "function",
                          "function": {"name": item.get("name"), "arguments": item.get("arguments", "")}})
        elif kind == "reasoning":
            summaries.extend(p["text"] for p in item.get("summary") or () if p.get("text"))
    message = {"role": "assistant", "content": "".join(text) or None, "model": response.get("model"),
               "tool_calls": calls, "reasoning_content": "\n".join(summaries) or None}
    if preserve:
        message["_responses_output"] = output
    finish = "tool_calls" if calls else "stop"
    if status == "incomplete":
        reason = (response.get("incomplete_details") or {}).get("reason")
        finish = "content_filter" if reason == "content_filter" else "length"
    return 200, {"choices": [{"message": message, "finish_reason": finish}], "usage": response.get("usage")}, None


class Pieces:
    """Stream the first Python call while assembling output items by their Responses output index."""

    def __init__(self, stream_cell=None, *, preserve=True):
        self.stream_cell = stream_cell
        self.preserve = preserve
        self.first_s = None
        self.items: dict[int, dict] = {}
        self.index: dict[str, int] = {}
        self.arguments: dict[int, list[str]] = {}
        self.text: dict[int, list[str]] = {}
        self.first_call = None
        self.response = None

    def add(self, data: str) -> tuple | None:
        try:
            event = json.loads(data)
        except ValueError:
            return 0, None, "unreadable Responses event"
        if not isinstance(event, dict):
            return 0, None, "invalid Responses event"
        kind = event.get("type")
        if kind in ("error", "response.failed") or event.get("error"):
            error = event.get("error") or (event.get("response") or {}).get("error")
            return _failure(error or {"code": event.get("code"), "message": event.get("message") or kind})
        if kind in ("response.completed", "response.incomplete"):
            self.response = event.get("response") or {}
            if kind == "response.incomplete":
                self.response["status"] = "incomplete"
            return None

        i = event.get("output_index", self.index.get(event.get("item_id"), 0))
        if kind in ("response.output_item.added", "response.output_item.done"):
            item = event.get("item")
            if not isinstance(item, dict) or not item.get("type"):
                return 0, None, "invalid Responses output event"
            if "output_index" not in event:
                i = self.index.get(item.get("id"), len(self.items))
            if item.get("id"):
                self.index[item["id"]] = i
            self.items[i] = item
            if item["type"] == "function_call":
                if self.first_call is None:
                    self.first_call = i
                if item.get("arguments"):
                    self.arguments[i] = [item["arguments"]]
        elif kind == "response.function_call_arguments.delta":
            item = self.items.get(i, {})
            if not isinstance(event.get("delta"), str):
                return 0, None, "invalid Responses argument delta"
            pieces = self.arguments.setdefault(i, [])
            pieces.append(event["delta"])
            if (self.stream_cell is not None and i == self.first_call and item.get("name") == "python"
                    and item.get("call_id")):
                self.stream_cell.offer(item["call_id"], pieces)
        elif kind == "response.function_call_arguments.done" and isinstance(event.get("arguments"), str):
            self.arguments[i] = [event["arguments"]]
        elif kind == "response.output_text.delta" and isinstance(event.get("delta"), str):
            self.text.setdefault(i, []).append(event["delta"])
            self.on_text(event["delta"])
        return None

    def on_text(self, text: str) -> None:
        """The standalone Skydive command pipe consumes text as it arrives."""

    def answer(self) -> tuple:
        if self.response is None:
            return 0, None, "the Responses stream broke off before its final event"
        # Some relays send completed items followed by a terminal event with only usage.
        if not self.response.get("output") and (self.items or self.text):
            for i, parts in self.text.items():
                item = self.items.setdefault(i, {"type": "message", "role": "assistant"})
                if not item.get("content"):
                    item["content"] = [{"type": "output_text", "text": "".join(parts)}]
            for i, args in self.arguments.items():
                if i in self.items:
                    self.items[i]["arguments"] = "".join(args)
            self.response["output"] = [self.items[i] for i in sorted(self.items)]
        status, data, problem = answer(self.response, preserve=self.preserve)
        if status == 200:
            data["first_s"] = round(self.first_s or 0.0, 2)
        return status, data, problem
