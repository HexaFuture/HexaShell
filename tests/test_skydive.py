import base64
import json

import pytest

from hexashell.runtime import skydive
from hexashell.runtime.episode import Settings
from test_llm import FakeGateway, SSE, _delta, _sse


@pytest.fixture()
def pipe(tmp_path, monkeypatch):
    server = FakeGateway()
    config = tmp_path / "session.json"
    config.write_text(json.dumps({"context": "Wait for feedback before the next action. Test."}))
    monkeypatch.setattr(Settings, "api_key", lambda self: "test")
    settings = Settings(api_base=server.url)
    with skydive.ApiPipe(settings=settings, session_config=config, timeout=12) as stream:
        stream.frame(bytes(1280 * 720 * 3))
        yield server, stream
    server.close()


def answer(text):
    return 200, SSE, _sse(_delta(content=text), {"choices": [{"finish_reason": "stop"}]})


@pytest.mark.parametrize(("mode", "status"), [("checked", "SUCCESS"), ("stream", "ERROR"), ("one", "SUCCESS")])
def test_pipe(pipe, mode, status):
    server, stream = pipe
    stream.checked, stream.limit = mode == "checked", 1 if mode == "one" else 8
    server.script.extend([answer("click(\n640, 360)\nfinish('success', 'early')\n"),
                          answer("finish('success', 'verified')")])
    stream.event(dict(type="input.text.append", text="Task: test"))
    packet = stream.read()
    assert packet["command"] == dict(type="computer.click", x=640, y=360)
    cid = packet["command_id"]
    stream.append(json.dumps(dict(type="pyrua.result", command_id="wrong", status="SUCCESS")))
    result = json.dumps(dict(type="pyrua.result", command_id=cid, status=status)).encode()
    for i, part in enumerate([result[:13], result[13:]]):
        stream.append(json.dumps(dict(type="pyrua.result.part", command_id=cid, index=i, count=2,
                                      base64=base64.b64encode(part).decode())))
    assert "verified" in stream.read()["command"]["text"]
    assert len(server.bodies) == 2
    assert server.bodies[0]["max_completion_tokens"] == stream.s.max_tokens
    assert "tools" not in server.bodies[0]
    assert ("finish was held" in str(server.bodies[1])) == stream.checked


def test_no_replay_after_broken_stream(pipe):
    server, stream = pipe
    server.script.append((200, SSE, _sse(_delta(content="press('s')\n"), done=False)))
    stream.append("Task: test")
    msg = stream.read()
    assert msg["command"] == dict(type="computer.press", key="s")
    stream.append(json.dumps(dict(type="pyrua.result", command_id=msg["command_id"], status="SUCCESS")))
    with pytest.raises(EOFError, match="interrupted"):
        stream.read()
    assert len(server.bodies) == 1


def test_code_arm_and_packets():
    g = skydive.CodeGateway("http://localhost", "dummy", "test")
    body = g.body([], [{"type": "function"}])
    g.close()
    assert body["stream"] and body["tools"] and "max_tokens" not in body
    assert skydive.to_command('computer.text("locate(123)")') == dict(type="computer.text", text="locate(123)")
    n = 1280 * 720
    assert skydive.to_rgb(bytes([16]) * n + bytes([128]) * (n // 2), b"I420").getpixel((0, 0)) == (0, 0, 0)
