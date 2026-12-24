import base64
import json

import pytest

from hexashell.runtime import skydive
from hexashell.runtime.episode import Settings
from test_llm import FakeGateway, SSE, _delta, _sse


@pytest.fixture(params=["responses", "chat"])
def pipe(tmp_path, monkeypatch, request):
    server = FakeGateway()
    config = tmp_path / "session.json"
    config.write_text(json.dumps({"context": "Wait for feedback before the next action. Test."}))
    monkeypatch.setattr(Settings, "api_key", lambda self: "test")
    settings = Settings(api_base=server.url, api_protocol=request.param)
    with skydive.ApiPipe(settings=settings, session_config=config, timeout=12) as stream:
        stream.frame(bytes(1280 * 720 * 3))
        yield server, stream
    server.close()


def answer(text, protocol):
    if protocol == "responses":
        output = [{"type": "message", "role": "assistant", "content": [{"type": "output_text", "text": text}]}]
        return 200, SSE, _sse({"type": "response.output_text.delta", "delta": text},
                              {"type": "response.completed", "response": {"output": output}})
    return 200, SSE, _sse(_delta(content=text), {"choices": [{"finish_reason": "stop"}]})


@pytest.mark.parametrize(("mode", "status"), [("checked", "SUCCESS"), ("stream", "ERROR"), ("one", "SUCCESS")])
def test_pipe(pipe, mode, status):
    server, stream = pipe
    stream.checked, stream.limit = mode == "checked", 1 if mode == "one" else 8
    protocol = stream.s.api_protocol
    server.script.extend([answer("click(\n640, 360)\nfinish('success', 'early')\n", protocol),
                          answer("finish('success', 'verified')", protocol)])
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
    key = "max_output_tokens" if protocol == "responses" else "max_completion_tokens"
    assert server.bodies[0][key] == stream.s.max_tokens
    assert "tools" not in server.bodies[0]
    assert ("finish was held" in str(server.bodies[1])) == stream.checked


def test_no_replay_after_broken_stream(pipe):
    server, stream = pipe
    part = _delta(content="press('s')\n")
    if stream.s.api_protocol == "responses":
        part = {"type": "response.output_text.delta", "delta": "press('s')\n"}
    server.script.append((200, SSE, _sse(part, done=False)))
    stream.append("Task: test")
    msg = stream.read()
    assert msg["command"] == dict(type="computer.press", key="s")
    stream.append(json.dumps(dict(type="pyrua.result", command_id=msg["command_id"], status="SUCCESS")))
    with pytest.raises(EOFError, match="interrupted"):
        stream.read()
    assert len(server.bodies) == 1


def test_code_arm_and_packets():
    g = skydive.CodeGateway("http://localhost", "dummy", "test", api_protocol="chat")
    body = g.body([], [{"type": "function"}])
    g.close()
    assert body["stream"] and body["tools"] and "max_tokens" not in body
    assert skydive.to_command('computer.text("locate(123)")') == dict(type="computer.text", text="locate(123)")
    n = 1280 * 720
    assert skydive.to_rgb(bytes([16]) * n + bytes([128]) * (n // 2), b"I420").getpixel((0, 0)) == (0, 0, 0)
