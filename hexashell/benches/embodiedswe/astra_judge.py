"""Optional GPT-6.3 Astra final-frame judge for the pinned EmbodiedSWE checkout.

Prepare a private copy of the export tools before generating Harbor receipts.
Only the verifier mounts the Unix socket. Model credentials remain on the host.
"""

from __future__ import annotations

import argparse
import ast
import base64
import fcntl
import http.server
import inspect
import json
import os
import shutil
import socketserver
from pathlib import Path

import httpx

MODEL = "gpt-6.3-astra"
READ_TIMEOUT = 150  # The injected function uses the upstream module’s value.
GRADERS = Path("robobench/suites/deformable/grader")
SOCKET = "/run/embodiedswe-judge.sock"


def _post(payload: dict) -> tuple[int, dict, str]:
    """Injected into the exported grader. Keep its retries, audit and strict parsing."""
    import http.client
    import json
    import socket
    import uuid

    logid = "hexashell-" + uuid.uuid4().hex
    conn = http.client.HTTPConnection("localhost", timeout=READ_TIMEOUT)
    conn.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        conn.sock.settimeout(READ_TIMEOUT)
        conn.sock.connect("/run/embodiedswe-judge.sock")
        conn.request("POST", "/v1/responses", json.dumps(payload).encode(),
                     {"Content-Type": "application/json", "X-Request-Id": logid})
        response = conn.getresponse()
        return response.status, json.loads(response.read()), logid
    finally:
        conn.close()


def _constant(path, name):
    for node in ast.parse(path.read_text()).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == name:
            return ast.literal_eval(node.value)
    raise ValueError(f"Missing {name} in {path}")


def prompts(root):
    grader = root / GRADERS
    system = _constant(grader / "vlm_judge.py", "SYSTEM_PROMPT")
    tasks = {_constant(grader / f"{task}.py", "GATE_PROMPT") for task in ("tshirt", "latte", "dumpling", "shoe_knot")}
    return system, tasks


def patch_grader(path):
    """Limit the adaptation to the endpoint, model and transport of the visual gate."""
    source = path.read_text()
    start = source.index("# seed-code.bytedance.com:")
    end = source.index("READ_TIMEOUT = ", start)
    source = source[:start] + f'MODEL = "{MODEL}"\n' + source[end:]
    start = source.index("def _post(")
    end = source.index("def _message_text(", start)
    source = source[:start] + inspect.getsource(_post) + "\n\n" + source[end:]
    source = source.replace("gpt-5.6-terra", MODEL)
    compile(source, str(path), "exec")
    path.write_text(source)


def prepare(root, output):
    """Copy only the files required for export. Never rewrite an existing dataset."""
    prompts(root)
    output.mkdir(parents=True, exist_ok=False)
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc")
    for sub in ("eval/harbor_support", "eval/envbuild", "eval/tools", "eval/prompts"):
        shutil.copytree(root / sub, output / sub, ignore=ignore)
    for sub in ("eval/scripts/harbor_benchmark.py", "eval/grader/grade.py"):
        (output / sub).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / sub, output / sub)
    for path in (root / "robobench/suites").glob("*/grader"):
        shutil.copytree(path, output / path.relative_to(root), ignore=ignore)
    patch_grader(output / GRADERS / "vlm_judge.py")
    # Generate the verifier-only Compose overlay as part of the official export,
    # before its file inventory and content hash are computed.
    support = output / "eval/harbor_support"
    templates = support / "templates"
    compose = (templates / "docker-compose.yaml").read_text()
    compose += '\n    volumes:\n      - "${HEXASHELL_JUDGE_SOCKET:?Set HEXASHELL_JUDGE_SOCKET}:' + SOCKET + ':ro"\n'
    (templates / "judge-compose.yaml").write_text(compose)
    exporter = support / "export.py"
    source = exporter.read_text()
    old = 'shutil.copy2(TEMPLATES / "docker-compose.yaml", context / "docker-compose.yaml")'
    new = ('shutil.copy2(TEMPLATES / ("judge-compose.yaml" if context == tests and task.backend == "newton" '
           'else "docker-compose.yaml"), context / "docker-compose.yaml")')
    key = "${VLM_JUDGE_API_KEY:-}"
    if source.count(old) != 1 or source.count(key) != 1:
        raise ValueError("Use the EmbodiedSWE exporter at 67f44e8")
    source = source.replace(old, new).replace(key, "unix-verifier-transport")
    compile(source, str(exporter), "exec")
    exporter.write_text(source)


def request_for_judge(payload, system, tasks):
    """Reconstruct the one supported request from the upstream prompt and final PNG."""
    text, image = payload["input"][0]["content"]
    url = image["image_url"]
    if (payload["model"] != MODEL or payload["instructions"] != system
            or payload["reasoning"] != {"effort": "medium"} or text["type"] != "input_text"
            or text["text"] not in tasks or image["type"] != "input_image"
            or not url.startswith("data:image/png;base64,")
            or not base64.b64decode(url.split(",", 1)[1], validate=True).startswith(b"\x89PNG\r\n\x1a\n")):
        raise ValueError("Unexpected final-frame request")
    return {"model": MODEL, "instructions": system, "reasoning": {"effort": "medium"},
            "input": [{"role": "user", "content": [{"type": "input_text", "text": text["text"]},
                                                   {"type": "input_image", "image_url": url, "detail": "high"}]}]}


class Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True


class Judge(http.server.BaseHTTPRequestHandler):
    def address_string(self):
        return "verifier"

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.path != "/v1/responses" or not 0 < size <= 15_000_000:
                raise ValueError("Invalid request")
            data = request_for_judge(json.loads(self.rfile.read(size)), *self.server.prompts)
        except (ValueError, KeyError, TypeError, IndexError, AttributeError):
            self.send_error(400)
            return
        try:
            response = self.server.client.post(self.server.url, json=data)
            code = response.status_code
            body = response.json() if code == 200 else {"error": f"Gateway HTTP {code}"}
            if code == 200 and not body.get("model", "").startswith(MODEL):
                raise ValueError("Unexpected response model")
        except (httpx.HTTPError, ValueError, AttributeError):
            code, body = 502, {"error": "Judge transport or model mismatch"}
        raw = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)


def serve(root, path):
    from ...runtime.episode import Settings

    cfg = Settings.from_config({})
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    if path.parent.stat().st_mode & 0o077 or path.parent.stat().st_uid != os.getuid():
        raise ValueError("Choose a socket in a private directory owned by your account (0700)")
    with path.with_suffix(".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if path.is_socket():
            path.unlink()
        headers = {"Authorization": "Bearer " + cfg.api_key()}
        with httpx.Client(headers=headers, timeout=140, trust_env=False) as client, Server(str(path), Judge) as srv:
            # Docker's non-root grader UID can differ from the host UID. Only the
            # socket is bound into its container. The private host directory stays 0700.
            path.chmod(0o666)
            srv.client = client
            srv.url = cfg.api_base.rstrip("/") + "/responses"
            srv.prompts = prompts(root)
            try:
                srv.serve_forever()
            finally:
                path.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare", "serve"])
    parser.add_argument("path", type=Path, help="New exporter directory or private socket path")
    parser.add_argument("--root", type=Path, default=os.getenv("HEXASHELL_EMBODIEDSWE_ROOT"))
    args = parser.parse_args()
    if not args.root:
        parser.error("Set HEXASHELL_EMBODIEDSWE_ROOT or supply --root")
    (prepare if args.action == "prepare" else serve)(args.root.resolve(), args.path.absolute())


if __name__ == "__main__":
    main()
