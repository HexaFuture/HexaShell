"""OpenAI Responses wire format, stateless history and streaming execution."""

import json
import time
from pathlib import Path

import httpx
import numpy as np
import pytest
import yaml

from hexashell.runtime import llm, stream_exec
from hexashell.runtime.conversation import Conversation
from hexashell.runtime.episode import Settings, TOOLS
from test_llm import _events


def call(name, cid, code):
    return dict(type="function_call", id="fc_" + cid, call_id=cid, name=name,
                arguments=json.dumps({"code": code}), status="completed")


def message(text):
    return dict(type="message", role="assistant", content=[dict(type="output_text", text=text, annotations=[])])


REASON = dict(type="reasoning", id="rs_x", encrypted_content="opaque+/=", summary=[])
OUTPUT = [REASON, message("Look"), call("python", "a", "robot.look()"), message(" again"),
          call("python", "b", "print(2)")]
USAGE = dict(input_tokens=13, output_tokens=7, input_tokens_details={"cached_tokens": 5},
             output_tokens_details={"reasoning_tokens": 3})


def test_chat_defaults(monkeypatch):
    monkeypatch.delenv("HEXASHELL_API_PROTOCOL", raising=False)
    root = Path(__file__).resolve().parents[1]
    assert Settings().api_protocol == "chat" and Settings().preserve_reasoning_output
    for path in ("config/benches.yml", "xpolicylab/HexaShell/deploy.yml"):
        assert Settings.from_config(yaml.safe_load((root / path).read_text())).api_protocol == "chat"
    gw = llm.Gateway("http://test/v1", "k", "m")
    try:
        assert gw.url.endswith("/chat/completions")
        assert "messages" in gw.body([], TOOLS) and not gw.preserve_reasoning_output
    finally:
        gw.close()


def test_protocol_selection(monkeypatch):
    monkeypatch.setenv("HEXASHELL_API_PROTOCOL", "responses")
    monkeypatch.setenv("HEXASHELL_PRESERVE_REASONING_OUTPUT", "0")
    settings = Settings.from_config({"api_protocol": "chat", "preserve_reasoning_output": True})
    assert settings.api_protocol == "responses" and not settings.preserve_reasoning_output
    for protocol in ("chat", "chat_completions", "responses", "response"):
        gw = llm.Gateway("http://test/v1", "k", "m", api_protocol=protocol)
        try:
            assert gw.url.endswith("/chat/completions" if protocol.startswith("chat") else "/responses")
        finally:
            gw.close()
    with pytest.raises(ValueError, match="api_protocol"):
        llm.Gateway("http://test/v1", "k", "m", api_protocol="unknown")


@pytest.mark.parametrize("mode", ["sse", "json", "json_when_streaming"])
def test_stateless_two_turns(mode):
    requests = []

    def respond(request):
        assert request.url.path == "/v1/responses"
        requests.append(json.loads(request.content))
        result = {"model": "m", "output": OUTPUT, "usage": USAGE, "status": "completed"}
        if mode != "sse":
            return httpx.Response(200, json=result)
        events = _events({"type": "response.output_text.delta", "delta": "Lo"},
                         {"type": "response.output_item.done", "output_index": 0, "item": REASON},
                         {"type": "response.completed", "response": result})
        return httpx.Response(200, headers={"content-type": "text/event-stream"}, content=b"".join(events))

    gw = llm.Gateway("http://test/v1", "k", "m", api_protocol="responses", stream=mode != "json", retries=0)
    gw.close()
    gw._http = httpx.Client(transport=httpx.MockTransport(respond), headers=gw._http.headers)
    conv = Conversation("rules")
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    conv.user("task", [conv.picture(rgb, "start", pinned=True)])
    try:
        reply = gw.ask(conv.wire(), TOOLS, deadline=time.monotonic() + 10)
        assert reply.text == "Look again" and reply.reasoning is None and reply.finish_reason == "tool_calls"
        assert [c["id"] for c in reply.calls] == ["a", "b"]
        assert reply.usage == {"prompt": 13, "completion": 7, "cached": 5, "reasoning": 3}
        conv.assistant(reply.text, reply.calls, responses_output=reply.raw_message["_responses_output"])
        conv.tool("a", "observed")
        conv.tool("b", "2")
        conv.user("new", [conv.picture(rgb, "look")])
        gw.ask(conv.wire(), TOOLS, deadline=time.monotonic() + 10)
        first, second = requests
        assert first["store"] is False and first["stream"] == (mode != "json")
        assert first["include"] == ["reasoning.encrypted_content"] and first["instructions"] == "rules"
        assert first["max_output_tokens"] == 8192 and first["reasoning"] == {"effort": "high"}
        assert first["tools"][0] == {"type": "function", "strict": False, **TOOLS[0]["function"]}
        assert first["tool_choice"] == "auto"
        assert not {"messages", "stream_options", "max_tokens", "previous_response_id"} & first.keys()
        assert first["input"][0]["content"][-1]["type"] == "input_image"
        assert second["input"][:-3] == first["input"] + OUTPUT
        assert second["input"][-3:-1] == [{"type": "function_call_output", "call_id": "a", "output": "observed"},
                                          {"type": "function_call_output", "call_id": "b", "output": "2"}]
        assert second["input"][-1]["content"][-1]["image_url"].startswith("data:image/jpeg;base64,")
        assert conv.for_record()[2]["_responses_output"] == OUTPUT
        assert gw.settings()["include"] == first["include"] and gw.settings()["store"] is False
        conv.replace(conv.messages[:2])
        assert gw.body(conv.wire(), TOOLS, "none")["input"] == first["input"]
    finally:
        gw.close()


def test_no_preservation_reconstructs_tools_without_opaque_data():
    gw = llm.Gateway("http://test/v1", "k", "m", api_protocol="responses", preserve_reasoning_output=False)
    try:
        for status in ("completed", "incomplete"):
            parts = gw.pieces()
            parts.add(json.dumps({"type": "response." + status, "response": {"output": OUTPUT}}))
            _, data, _ = parts.answer()
            choice = data["choices"][0]
            assert choice["finish_reason"] == ("length" if status == "incomplete" else "tool_calls")
            assert "_responses_output" not in choice["message"]
            body = gw.body([dict(choice["message"], _responses_output=OUTPUT)], TOOLS, "none")
            assert "include" not in body and "encrypted_content" not in json.dumps(body)
            assert body["tool_choice"] == "none"
            assert [it.get("call_id") for it in body["input"]] == [None, "a", "b"]
    finally:
        gw.close()


def test_only_the_first_function_can_start_early():
    gw = llm.Gateway("http://test/v1", "k", "m", api_protocol="responses")
    try:
        cell = stream_exec.StreamCell()
        parts = gw.pieces(cell)
        output = [REASON, call("ledger", "a", "plan"), call("python", "b", "robot.wait(1)\nprint(2)")]
        for i, item in enumerate(output):
            start = dict(item, arguments="") if i else item
            parts.add(json.dumps(dict(type="response.output_item.added", output_index=i, item=start)))
        parts.add(json.dumps(dict(type="response.function_call_arguments.delta", output_index=2,
                                  item_id="fc_b", delta='{"code":"robot.wait(1)\\nprint')))
        assert not cell.prefix
        for i in (2, 0, 1):
            parts.add(json.dumps(dict(type="response.output_item.done", output_index=i, item=output[i])))
        parts.add(json.dumps({"type": "response.completed", "response": {"usage": USAGE}}))
        assert parts.answer()[1]["choices"][0]["message"]["_responses_output"] == output
    finally:
        gw.close()


def test_failure_before_execution_can_retry_but_refusals_do_not_change_protocol(monkeypatch):
    seen = []
    events = iter([{"type": "response.output_text.delta", "delta": "lost"},
                   {"type": "response.completed", "response": {"output": [message("ok")]}},
                   {"type": "response.failed", "response": {"error": {"code": "invalid_encrypted_content"}}},
                   {"type": "error", "code": "context_length_exceeded"}])

    def respond(request):
        seen.append((request.url, request.content))
        return httpx.Response(200, headers={"content-type": "text/event-stream"}, content=b"".join(_events(next(events))))

    monkeypatch.setattr(llm, "RETRY_PAUSE", (0, 1, 0))
    gateway = llm.Gateway("http://test/v1", "k", "m", api_protocol="responses", retries=1)
    gateway.close()
    gateway._http = httpx.Client(transport=httpx.MockTransport(respond))
    try:
        messages = [{"role": "assistant", "content": "ok", "_responses_output": [REASON, message("ok")]}]
        reply = gateway.ask(messages, [], deadline=time.monotonic() + 10)
        assert reply.text == "ok" and reply.attempts == 2
        for kind in ("refused", "context"):
            with pytest.raises(llm.GatewayError) as exc:
                gateway.ask(messages, [], deadline=time.monotonic() + 10)
            assert exc.value.kind == kind
        assert len(seen) == 4 and all(url.path == "/v1/responses" and data == seen[0][1] for url, data in seen)
    finally:
        gateway.close()


def test_picture_trimming_keeps_native_turns_and_chat_ignores_them():
    conv = Conversation("rules")
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    conv.user("start", [conv.picture(rgb, "start", pinned=True)])
    for i in range(20):
        conv.assistant("look", [], responses_output=[dict(REASON, id=f"rs_{i}"), message("look")])
        conv.user("photo", [conv.picture(rgb, f"look {i}")])
    assert conv.trim() and conv.live_counts()[0] == 10
    gateway = llm.Gateway("http://test/v1", "k", "m", api_protocol="responses")
    chat = llm.Gateway("http://test/v1", "k", "m", api_protocol="chat")
    try:
        items = gateway.body(conv.wire(), [])["input"]
        images = [part for item in items for part in item.get("content", []) if part["type"] == "input_image"]
        assert len(images) == 10 and images[0] == items[0]["content"][-1] and images[-1] == items[-1]["content"][-1]
        assert [item["id"] for item in items if item["type"] == "reasoning"] == [f"rs_{i}" for i in range(20)]
        assert "_responses_output" not in json.dumps(chat.body(conv.wire(), []))
        assert conv.messages[2]["_responses_output"][0]["id"] == "rs_0"
    finally:
        gateway.close()
        chat.close()
