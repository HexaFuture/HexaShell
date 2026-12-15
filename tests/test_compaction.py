"""Context compaction (hexashell/runtime/compaction.py, Episode._compact): the count and the limit, the summary
request and what replaces the conversation, the fallback without a summary, and the gateway's too-long refusal.

Run: ``python tests/test_compaction.py`` (or with pytest) from the HexaShell-1.5 checkout, in the policy
environment.  Needs neither the simulator nor a model: the episodes run against the fake table with scripted
replies.
"""

from __future__ import annotations

import json
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from hexashell.runtime import compaction, conversation, episode, llm  # noqa: E402
from hexashell.runtime.llm import GatewayError, Reply  # noqa: E402

# what vLLM said when the 27B's conversation outgrew its 262,144 tokens
VLLM_INPUT = ('{"error": {"message": "Input length (263225) exceeds model\'s maximum context length (262144).", '
              '"type": "BadRequestError", "param": null, "code": 400}}')
VLLM_TOTAL = ('{"error": {"message": "This model\'s maximum context length is 262144 tokens. However, you requested '
              '16384 output tokens and your prompt contains at least 245761 input tokens, for a total of at least '
              '262145 tokens. Please reduce the length of the input prompt or the number of requested output tokens. '
              '(parameter=input_tokens, value=245761)", "type": "BadRequestError", "param": null, "code": 400}}')
#: a 100k window and 1000-token replies: compacted at 90,000 tokens (90%), with room up to 97,000
SMALL = {"HEXASHELL_CONTEXT_WINDOW": "100000", "HEXASHELL_MAX_TOKENS": "1000"}


# -- the count and the limit --------------------------------------------------------------------------
def test_compact_at():
    assert compaction.compact_at(262_144, 8192) == 235_929  # 90% of the window
    assert compaction.compact_at(262_144, 16_384) == 235_929
    assert compaction.compact_at(262_144, 32_000) == 262_144 - 32_000 - compaction.HEADROOM  # the reply must fit
    assert compaction.compact_at(262_144, 8192, 100_000) == 100_000
    assert compaction.compact_at(262_144, 8192, 300_000) == 235_929  # never above 90%
    assert compaction.compact_at(0, 8192) == 0 and compaction.compact_at(-1, 8192, 5) == 0  # off


def test_token_estimates():
    assert [compaction.text_tokens(t) for t in ("", None, "abcd", "abcde", "é", "\ud800")] == [0, 0, 1, 2, 1, 1]
    pictures = {"role": "user", "content": [{"type": "text", "text": "abcd"},
                                            {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,xx"}}]}
    assert compaction.message_tokens(pictures) == 1 + compaction.PICTURE_TOKENS
    call = {"id": "c", "type": "function", "function": {"name": "python", "arguments": '{"code": "x"}'}}
    reply = {"role": "assistant", "content": "abcd", "tool_calls": [call], "reasoning": "abcdefgh",
             "_blocks": [{"type": "thinking", "thinking": "a" * 40, "signature": "s" * 400},
                         {"type": "text", "text": "abcd"}, {"type": "tool_use", "id": "c", "name": "python"}]}
    # text 1, the call's name 2 and arguments 4, the reasoning 2, the thinking block 10 (not its signature)
    assert compaction.message_tokens(reply) == 1 + 2 + 4 + 2 + 10
    tools = episode.TOOLS
    assert compaction.conversation_tokens([pictures, reply], tools) == (compaction.message_tokens(pictures)
                                                                        + compaction.message_tokens(reply)
                                                                        + compaction.text_tokens(json.dumps(tools)))


def _conversation() -> list[dict]:
    """system, card, a summary, then three replies: with a thinking block and a tool call, a picture message after
    the second, a nudge after the third."""
    def reply(n, size):
        return {"role": "assistant", "content": "",
                "tool_calls": [{"id": f"c{n}", "type": "function",
                                "function": {"name": "python", "arguments": json.dumps({"code": "x" * size})}}],
                "_blocks": [{"type": "thinking", "thinking": "t", "signature": "s"},
                            {"type": "tool_use", "id": f"c{n}", "name": "python", "input": {}}]}
    return [{"role": "system", "content": "system"},
            {"role": "user", "content": [{"type": "text", "text": "card"}]},
            {"role": "user", "content": compaction.SUMMARY_PREFIX + "\nearlier"},
            reply(1, 400), {"role": "tool", "tool_call_id": "c1", "content": "one"},
            reply(2, 400), {"role": "tool", "tool_call_id": "c2", "content": "two"},
            {"role": "user", "content": [{"type": "text", "text": "Pictures"},
                                         {"type": "image_url", "image_url": {"url": "data:,"}}]},
            reply(3, 400), {"role": "tool", "tool_call_id": "c3", "content": "three"},
            {"role": "user", "content": "nudge"}]


def test_leave_out_oldest_replies():
    messages = _conversation()
    assert compaction.replies(messages, 2) == [(3, 5), (5, 8), (8, 11)]
    out, n = compaction.without_oldest(messages, 2, 1)  # at least one goes
    assert n == 1 and [m.get("tool_call_id") for m in out if m["role"] == "tool"] == ["c2", "c3"]
    assert out[:3] == messages[:3], "the head and the summary stay"
    assert all(b["type"] != "thinking" for m in out for b in m.get("_blocks") or []), "kept replies lose thinking"
    assert messages[5]["_blocks"][0]["type"] == "thinking", "the conversation itself is not changed"
    size = sum(compaction.message_tokens(m) for m in messages[3:5])
    out, n = compaction.without_oldest(messages, 2, size + 1)  # one reply does not free enough: two go
    assert n == 2 and [m.get("tool_call_id") for m in out if m["role"] == "tool"] == ["c3"]
    out, n = compaction.without_oldest(messages, 2, 10**9)
    assert n == 3 and out == messages[:3]
    assert compaction.without_oldest(messages[:3], 2, 10) == (messages[:3], 0)


def test_newest_replies():
    messages = _conversation()
    kept, gone = compaction.newest_replies(messages, 2, 0)  # the last one, whatever it costs
    assert gone == 2 and [m["role"] for m in kept] == ["assistant", "tool", "user"]
    assert kept[0]["tool_calls"][0]["id"] == "c3" and kept[0]["_blocks"][0]["type"] == "tool_use"
    kept, gone = compaction.newest_replies(messages, 2, 10**9)
    assert gone == 0 and len(kept) == len(messages) - 3
    assert compaction.newest_replies(messages[:3], 2, 10) == ([], 0)


def test_summary_text():
    text = "<think>plan</think>\n## Progress\nx = 1 <tool_call>{}</tool_call>"
    assert compaction.summary_text(text) == "## Progress\nx = 1"
    assert compaction.summary_text("Done.\n<tool_call>{\"name\": \"python\"") == "Done."  # cut off
    assert compaction.summary_text("<think>only thinking") == "" and compaction.summary_text(None) == ""
    assert compaction.is_summary({"role": "user", "content": compaction.SUMMARY_PREFIX + "\nx"})
    assert not compaction.is_summary({"role": "assistant", "content": compaction.SUMMARY_PREFIX})
    request = compaction.summary_request([{"role": "system", "content": "s"}])
    assert request[-1] == {"role": "user", "content": compaction.SUMMARIZATION_PROMPT} and len(request) == 2


def test_conversation_replace():
    conv = conversation.Conversation("system", images_max=3, images_low=2)
    image = np.zeros((48, 64, 3), np.uint8)
    conv.user("card", [conv.picture(image, "head at the start", pinned=True)])
    conv.head = len(conv.messages)
    conv.assistant("", [{"id": "c1", "type": "function", "function": {"name": "python", "arguments": "{}"}}])
    conv.tool("c1", "ok")
    conv.user("Pictures", [conv.picture(image, "look"), conv.picture(image, "look")])
    assert conv.live_counts()[0] == 3
    gone = conv.replace(conv.messages[:conv.head] + [{"role": "user", "content": "summary"}])
    assert gone == [2, 3] and conv.compacted == 2 and conv.live_counts()[0] == 1 and len(conv.messages) == 3
    conv.user("Pictures", [conv.picture(image, "look") for _ in range(4)])  # the window still works after it
    assert conv.trim() == [4, 5, 6] and conv.live_counts()[0] == 2  # down to images_low, the start picture kept


# -- the gateway ----------------------------------------------------------------------------------------
def test_too_long_is_told_apart():
    for problem in (VLLM_INPUT, VLLM_TOTAL, '{"error": {"code": "context_length_exceeded"}}',
                    '{"type": "error", "error": {"type": "invalid_request_error", '
                    '"message": "prompt is too long: 210000 tokens > 200000 maximum"}}',
                    "input length and `max_tokens` exceed context limit: 198000 + 8192 > 200000"):
        assert llm.TOO_LONG.search(problem), problem
    for problem in ("Invalid value for 'tool_choice'", "messages: text content blocks must be non-empty"):
        assert not llm.TOO_LONG.search(problem), problem
    gw = llm.Gateway("http://127.0.0.1:9/v1", "k", "m")
    for status, problem, kind in ((400, VLLM_INPUT, "context"), (413, "prompt is too long", "context"),
                                  (400, "Invalid value for 'tool_choice'", "refused"),
                                  (404, "context length", "refused")):
        gw._post = lambda payload, timeout_s, s=status, p=problem: (s, None, p)
        try:
            gw.ask([{"role": "user", "content": "hi"}], [], deadline=time.monotonic() + 30)
        except GatewayError as exc:
            assert exc.kind == kind and exc.status == status, (status, problem, exc.kind)
        else:
            raise AssertionError("no error")


def test_tool_choice():
    messages = [{"role": "system", "content": "s"}, {"role": "user", "content": "u"}]
    gw = llm.Gateway("http://127.0.0.1:9/v1", "k", "m")
    assert gw.body(messages, episode.TOOLS)["tool_choice"] == "auto"
    assert gw.body(messages, episode.TOOLS, "none")["tool_choice"] == "none"
    claude = llm.AnthropicGateway("http://127.0.0.1:9/v1", "k", "m")
    assert claude.body(messages, episode.TOOLS)["tool_choice"] == {"type": "auto"}
    body = claude.body(messages, episode.TOOLS, "none")
    assert body["tool_choice"] == {"type": "none"} and len(body["tools"]) == len(episode.TOOLS)


# -- whole episodes ---------------------------------------------------------------------------------------
class CompactionGateway:
    """Each request takes the next scripted item: ("calls", [tool calls], prompt), a reply whose request the
    gateway counted as ``prompt`` tokens; ("text", text, prompt); or ("raise", GatewayError).  Every request is
    kept with its tool_choice in ``seen``."""

    script: list = []
    seen: list = []

    def __init__(self, *args, log=None, **kwargs):
        self.turn = 0

    def settings(self) -> dict:
        return {"model": "compaction-test"}

    def ask(self, messages, tools, *, deadline=None, stop=None, tool_choice="auto") -> Reply:
        import fakes

        type(self).seen.append((messages, tool_choice))
        script = type(self).script
        item = script[self.turn] if self.turn < len(script) else ("calls", [fakes.finish_call()], 100)
        self.turn += 1
        kind, what, *prompt = item
        if kind == "raise":
            raise what
        usage = {"prompt": prompt[0], "completion": 20}
        if kind == "text":
            return Reply(text=what, calls=[], finish_reason="stop", usage=usage)
        calls = [dict(c, id=c.get("id") or f"call_{self.turn}_{i}") for i, c in enumerate(what)]
        return Reply(text="", calls=calls, finish_reason="tool_calls", usage=usage)

    def close(self) -> None:
        pass


def _run(script, env) -> tuple[Path, dict, list, list, list]:
    """A whole episode against the fake table; (record folder, result, events, cells by code, requests)."""
    import fakes
    from hexashell.xpl import adapter

    out = Path(tempfile.mkdtemp(prefix="hexashell-compaction-"))
    saved = dict(os.environ)
    os.environ.update({"HEXASHELL_RESULT_DIR": str(out), "HEXASHELL_CELL_CPU_S": "5", "HEXASHELL_CELL_IDLE_S": "8",
                       "HEXASHELL_SAM3_URL": "", "HEXASHELL_MAX_TURNS": "20", **env})
    real = episode.Gateway
    CompactionGateway.script, CompactionGateway.seen = script, []
    episode.Gateway = CompactionGateway
    try:
        table = fakes.FakeTable([fakes.Box("red block", (0.05, -0.05, 0.79), (0.05, 0.05, 0.05))])
        host = adapter.PolicyHost({"policy_name": "HexaShell", "action_type": "joint", "poll_s": 0.2, "wrap_up_s": 60})
        fakes.drive(table, host)
        if host.thread is not None:
            host.thread.join(60)
    finally:
        episode.Gateway = real
        os.environ.clear()
        os.environ.update(saved)
    (folder,) = list(out.iterdir())
    result = json.loads((folder / "result.json").read_text())
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
    cells = {c["code"]: c for c in map(json.loads, (folder / "cells.jsonl").read_text().splitlines())}
    return folder, result, events, cells, CompactionGateway.seen


def _assistants(messages) -> list[dict]:
    return [m for m in messages if m["role"] == "assistant"]


def test_compaction_with_summary():
    """Past 90% of the window the model sums up; the summary takes the place of the replies after the card, and the
    Python session keeps its variables."""
    import fakes

    script = [("calls", [fakes.python_call("x = 41\nprint('x set')")], 1000),
              ("calls", [fakes.python_call("robot.look('head')")], 90_000),
              ("text", "<think>what to keep</think>\nx holds 41; the head camera showed the red block.", 92_000),
              ("calls", [fakes.python_call("print(x + 1)")], 3000),
              ("calls", [fakes.finish_call("stuck", "test")], 3100)]
    folder, result, events, cells, seen = _run(script, SMALL)
    assert result["end"] == "finish" and result["turns"] == 4 and not result["errors"], result
    assert result["compactions"] == 1 and result["pictures"]["compacted"] == 1, result
    assert result["tokens"]["prompt"] == 1000 + 90_000 + 92_000 + 3000 + 3100  # the summary's request counts
    assert next(e for e in events if e["kind"] == "start")["compact_at"] == 90_000
    [event] = [e for e in events if e["kind"] == "compaction"]
    assert (event["mode"], event["reason"], event["turn"], event["attempts"]) == ("summary", "context_limit", 2, 1)
    assert event["pictures_removed"] == [4] and event["replies"] == 2 and event["left_out_of_request"] == 0, event
    assert event["tokens_before"] >= 90_000 > event["tokens_after"], event
    # the summary request: the whole conversation and the prompt, with tool_choice none
    assert [c for _, c in seen] == ["auto", "auto", "none", "auto", "auto"]
    request = seen[2][0]
    assert request[-1] == {"role": "user", "content": compaction.SUMMARIZATION_PROMPT}
    assert request[:len(seen[1][0])] == seen[1][0] and len(_assistants(request)) == 2  # the same prefix
    # after it: the system prompt, the card with its three start pictures, and the summary
    after = seen[3][0]
    assert len(after) == 3 and after[0]["role"] == "system" and after[:2] == seen[0][0][:2]
    assert [p["type"] for p in after[1]["content"]].count("image_url") == 3
    text = after[2]["content"]
    assert after[2]["role"] == "user" and text.startswith(
        compaction.SUMMARY_PREFIX + "\nx holds 41; the head camera showed the red block.\n\n"
        "[Context compaction 1, after reply 2 of 20, step "), text
    assert "what to keep" not in text and text.endswith("Call robot.look() for current pictures.]")
    assert "42" in cells["print(x + 1)"]["output"], cells["print(x + 1)"]
    before = json.loads((folder / "transcript_before_compaction_1.json").read_text())
    assert len(_assistants(before)) == 2
    transcript = json.loads((folder / "transcript.json").read_text())
    assert transcript[2]["content"] == text and len(_assistants(transcript)) == 2  # replies 3 and 4
    shutil.rmtree(folder.parent)


def test_compaction_after_too_long_refusal():
    """The gateway refuses a request as too long although the estimate was below the limit: the summary request
    leaves out the oldest replies (once beforehand, once more when it is refused too), and the request is asked
    again after the compaction."""
    import fakes

    script = [("calls", [fakes.python_call(f"print('{c}' * 14000)")], prompt)
              for c, prompt in (("y", 1000), ("z", 5000), ("w", 9000))]
    script += [("raise", GatewayError(f"the gateway refused the request: 400 {VLLM_INPUT}", "context", 400)),
               ("raise", GatewayError(f"the gateway refused the request: 400 {VLLM_TOTAL}", "context", 400)),
               ("text", "Three long prints so far.", 20_000),
               ("calls", [fakes.python_call("print('after')")], 3000),
               ("calls", [fakes.finish_call()], 3100)]
    folder, result, events, cells, seen = _run(script, {"HEXASHELL_CONTEXT_WINDOW": "60000"})
    assert result["end"] == "finish" and result["turns"] == 5 and not result["errors"], result
    assert result["compactions"] == 1
    [event] = [e for e in events if e["kind"] == "compaction"]
    assert (event["mode"], event["reason"], event["attempts"], event["left_out_of_request"]) == (
        "summary", "context_refused", 2, 2), event
    assert event["tokens_before"] == 60_000 - 8192 and event["turn"] == 3
    assert [c for _, c in seen] == ["auto"] * 4 + ["none"] * 2 + ["auto"] * 2
    assert len(_assistants(seen[3][0])) == 3  # the refused request
    first, second = seen[4][0], seen[5][0]
    assert len(_assistants(first)) == 2 and "y" * 100 not in json.dumps(first) and "z" * 100 in json.dumps(first)
    assert len(_assistants(second)) == 1 and "w" * 100 in json.dumps(second)
    assert first[:2] == seen[0][0][:2] and second[-1]["content"] == compaction.SUMMARIZATION_PROMPT
    assert seen[6][0][2]["content"].startswith(compaction.SUMMARY_PREFIX + "\nThree long prints so far.")
    assert "after" in cells["print('after')"]["output"]
    shutil.rmtree(folder.parent)


def test_compaction_fallback_without_summary():
    """A summary, then a reply that brings no text (only a tool call, which is not run): the newest replies that fit
    in RETAINED_TOKENS stay, after the earlier summary and a note."""
    import fakes

    script = [("calls", [fakes.python_call("a = 1")], 1000),
              ("calls", [fakes.python_call("b = 2")], 90_000),
              ("text", "a and b are set.", 91_000),
              ("calls", [fakes.python_call("c = 3")], 2000),
              ("calls", [fakes.python_call("d = 4")], 90_000),
              ("calls", [fakes.python_call("print('not run')")], 92_000),
              ("calls", [fakes.python_call("print(a + b + c + d)")], 3000),
              ("calls", [fakes.finish_call()], 3100)]
    kept = compaction.RETAINED_TOKENS
    compaction.RETAINED_TOKENS = 1  # only the newest reply stays
    try:
        folder, result, events, cells, seen = _run(script, SMALL)
    finally:
        compaction.RETAINED_TOKENS = kept
    assert result["end"] == "finish" and result["compactions"] == 2 and result["turns"] == 6, result
    first, second = [e for e in events if e["kind"] == "compaction"]
    assert (first["mode"], first["turn"], second["mode"], second["turn"]) == ("summary", 2, "fallback", 4)
    assert second["summary"] is None and "no text" in second["problem"] and second["replies"] == 2, second
    assert [c for _, c in seen] == ["auto", "auto", "none", "auto", "auto", "none", "auto", "auto"]
    after = seen[6][0]
    assert [m["role"] for m in after] == ["system", "user", "user", "user", "assistant", "tool"], after
    assert after[2]["content"].startswith(
        compaction.SUMMARY_PREFIX + "\na and b are set.\n\n[Context compaction 1, after reply 2 of 20"), after[2]
    note = after[3]["content"]
    assert note.startswith("[Context compaction 2, after reply 4 of 20, step ") and (
        "no summary could be made, so reply 3 was left out with its cell outputs and pictures; reply 4 follows."
        in note), note
    assert json.loads(after[4]["tool_calls"][0]["function"]["arguments"])["code"] == "d = 4"
    assert after[5]["tool_call_id"] == after[4]["tool_calls"][0]["id"]
    assert "print('not run')" not in cells and "10" in cells["print(a + b + c + d)"]["output"]
    assert (folder / "transcript_before_compaction_2.json").exists()
    shutil.rmtree(folder.parent)


def test_compaction_failed_and_interrupted():
    """Without a summary and with nothing to leave out the conversation stays as it is; time running out during
    the summary request ends the episode."""
    import fakes

    script = [("calls", [fakes.python_call("print(1)")], 95_000),
              ("text", "<think>nothing else</think>", 95_000),
              ("calls", [fakes.finish_call()], 95_100)]
    folder, result, events, _, seen = _run(script, SMALL)
    [event] = [e for e in events if e["kind"] == "compaction"]
    assert event["mode"] == "failed" and event["messages"][0] == event["messages"][1], event
    assert result["end"] == "finish" and result["compactions"] == 0, result
    assert seen[2][0] == seen[1][0][:-1]  # asked again with the conversation unchanged
    shutil.rmtree(folder.parent)

    script = [("calls", [fakes.python_call("print(1)")], 95_000),
              ("raise", GatewayError("out of time before the model answered", "time"))]
    folder, result, events, _, seen = _run(script, SMALL)
    [event] = [e for e in events if e["kind"] == "compaction"]
    assert event["mode"] == "interrupted" and result["end"] == "time_limit" and result["turns"] == 1, (event, result)
    assert len(seen) == 2
    shutil.rmtree(folder.parent)


def test_compaction_off():
    import fakes

    script = [("calls", [fakes.python_call("print(1)")], 300_000), ("calls", [fakes.finish_call()], 300_000)]
    folder, result, events, _, seen = _run(script, {"HEXASHELL_CONTEXT_WINDOW": "0"})
    assert next(e for e in events if e["kind"] == "start")["compact_at"] == 0
    assert not [e for e in events if e["kind"] == "compaction"] and result["compactions"] == 0
    assert [c for _, c in seen] == ["auto", "auto"] and result["end"] == "finish"
    shutil.rmtree(folder.parent)


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    only = sys.argv[1:]
    failed = 0
    for name, fn in tests:
        if only and not any(o in name for o in only):
            continue
        try:
            fn()
            print(f"ok    {name}")
        except Exception as exc:  # noqa: BLE001
            failed += 1
            import traceback

            print(f"FAIL  {name}: {type(exc).__name__}: {exc}")
            traceback.print_exc()
    sys.exit(1 if failed else 0)
