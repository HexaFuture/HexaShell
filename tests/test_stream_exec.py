"""Exercise actual SSE parsing, the sandbox and episode records without an external model."""

import json
import threading

import httpx
import pytest

import fakes
from test_llm import _delta, _sse
from hexashell.kernel.host import Kernel
from hexashell.runtime import episode, llm, stream_exec
from hexashell.runtime.stream_exec import StreamCell
from hexashell.xpl.adapter import PolicyHost
from scripts.sft_views import views


def test_streaming_preserves_python_semantics(tmp_path):
    kernel = Kernel(tmp_path / "workspace", lambda *_: None)
    try:
        for code in [
            "s = '你好😀'\nif False:\n    s = None\n# keep the else\nelse:\n    print(s)\ns",
            "def f():\n    try:\n        return (1 +\n2)\n    finally:\n        print('ok')\nf()",
            'x = """first\nsecond"""\nx\nprint(x)\n42',
            "print('first')\n1 / 0\nprint('never')",
        ]:
            cell = StreamCell()
            pieces = []
            for char in json.dumps({"code": code}):
                pieces.append(char)
                cell.offer("a", pieces)
            assert cell.prefix and code.startswith(cell.prefix)
            cell.code = code
            cell.updates.put(None)
            first, _ = cell.take()
            split = kernel.run(first, more=cell.take)
            whole = kernel.run(code)
            assert (split.output, split.error) == (whole.output, whole.error)
    finally:
        kernel.close()


@pytest.mark.parametrize("mode", ["default", "off", "broken", "malformed", "duplicate", "terminal"])
@pytest.mark.parametrize("protocol", ["responses", "chat"])
def test_early_action_is_sent_once(tmp_path, monkeypatch, mode, protocol):
    moved = threading.Event()
    release = threading.Event()
    monkeypatch.delenv("HEXASHELL_STREAM_EXEC", raising=False)
    monkeypatch.setenv("HEXASHELL_API_PROTOCOL", protocol)
    if mode == "off":
        monkeypatch.setenv("HEXASHELL_STREAM_EXEC", "0")
    if mode == "terminal":
        monkeypatch.setattr(stream_exec, "TAIL_WAIT_S", 0.1)
    requests = []
    observed = []
    prefix = "robot.wait(1)\n"
    code = prefix + "robot.look()\nprint('done')\n2+3"
    args = json.dumps({"code": code})
    cut = args.index("look")

    class Table(fakes.FakeTable):
        def apply(self, action):
            super().apply(action)
            moved.set()

    class Stream(httpx.SyncByteStream):
        def __iter__(self):
            def piece(text):
                return _delta(tool_calls=[{"index": 0, "id": "first",
                                           "function": {"name": "python", "arguments": text}}])

            first = dict(type="function_call", id="fc_a", call_id="first", name="python", arguments="")
            reasoning = dict(type="reasoning", id="rs_a", encrypted_content="opaque")
            if protocol == "responses":
                yield from _sse({"type": "response.output_item.added", "output_index": 1, "item": first},
                                *[dict(type="response.function_call_arguments.delta", item_id="fc_a",
                                       output_index=1, delta=char) for char in args[:cut]], done=False)
            else:
                yield from _sse(piece(args[:cut]), done=False)
            observed.append(moved.wait(0.1 if mode == "off" else 5))
            if mode == "terminal":
                release.wait(5)  # The episode must finish even if the gateway is silent.
            if mode in ("broken", "terminal"):
                return
            if mode == "malformed":
                yield from _sse({"choices": [None]})
                return
            second = fakes.python_call("robot.wait(1)", "first") if mode == "duplicate" else (
                fakes.python_call("print('second')", "b"))
            if protocol == "responses":
                output = [reasoning, dict(first, arguments=args),
                          dict(type="function_call", id="fc_b", call_id=second["id"], **second["function"])]
                yield from _sse(dict(type="response.function_call_arguments.delta", item_id="fc_a",
                                     output_index=1, delta=args[cut:]),
                                {"type": "response.completed", "response": {"output": output}})
            else:
                yield from _sse(piece(args[cut:]), _delta(tool_calls=[dict(second, index=1)]),
                                {"choices": [{"finish_reason": "tool_calls"}]})

    def respond(request):
        requests.append(json.loads(request.content))
        return httpx.Response(200, headers={"Content-Type": "text/event-stream"}, stream=Stream())

    def gateway(*a, **kw):
        gw = llm.Gateway(*a, **kw)
        gw.close()
        gw._http = httpx.Client(transport=httpx.MockTransport(respond))
        return gw

    monkeypatch.setattr(episode, "Gateway", gateway)
    monkeypatch.setattr(episode.Settings, "api_key", lambda self: "test")
    host = PolicyHost({"api_base": "http://test.invalid", "result_dir": str(tmp_path), "poll_s": 0.1,
                       "max_turns": 1, "wrap_up_s": 3})
    table = Table([], step_limit=1 if mode == "terminal" else 400)
    try:
        fakes.drive(table, host, timeout_s=20)
        assert not host.thread.is_alive()
    finally:
        release.set()
    [path] = tmp_path.iterdir()
    result = json.loads((path / "result.json").read_text())
    assert result["end"] == ("episode_over" if mode == "terminal" else "turn_limit"), result
    assert result["settings"]["stream_exec_active"] == (mode != "off")
    assert len(requests) == table.step == 1 and observed == [mode != "off"]
    events = [json.loads(line) for line in (path / "events.jsonl").read_text().splitlines()]
    streamed = [e for e in events if e["kind"] == "stream_exec"]
    assert len(streamed) == int(mode != "off")
    cells = [json.loads(line) for line in (path / "cells.jsonl").read_text().splitlines()]
    messages = json.loads((path / "transcript.json").read_text())
    first = cells[0]
    assert first["turn"] == first["cell"] == first["step_after"] == 1 and first["step_before"] == 0
    assert messages[3]["tool_call_id"] == "first"
    if mode not in ("off", "default"):
        assert streamed[0]["partial"]
        assert "_responses_output" not in messages[2]
        if mode == "terminal":
            assert streamed[0]["error"] == "episode_over_timeout"
        assert len(cells) == 1 and first["code"] == prefix and "broke off" in first["error"]
        assert result["pictures"]["shown"] == 3  # no automatic image after a motion
        with pytest.raises(ValueError, match="interrupted"):
            views(path, True, False, True)
    else:
        assert first["code"] == code and first["output"] == "done\n5\n"
        assert len(cells) == 2 and cells[1]["output"] == "second\n"
        assert messages[4]["tool_call_id"] == "b" and result["pictures"]["shown"] == 4
        view = views(path, True, False, True)[0]
        assert view["turns"] == [1, 1] and "encrypted_content" not in json.dumps(view)
        if protocol == "responses":
            assert messages[2]["_responses_output"][0]["encrypted_content"] == "opaque"


def test_late_continuation_cannot_replay_a_cell(tmp_path):
    import os
    import signal

    kernel = Kernel(tmp_path / "workspace", lambda *_: None)
    try:
        kernel.start()
        assert kernel.run("moves = []").error is None
        source = "moves.append(1)\n"

        def interrupt():
            os.kill(kernel.proc.pid, signal.SIGINT)
            assert kernel.conn.poll(5)  # worker finished before the continuation arrived
            return source + "moves.append(2)", False

        result = kernel.run(source, more=interrupt)
        assert "Interrupted" in result.error
        assert kernel.run("moves").output == "[1]\n"
    finally:
        kernel.close()
