"""Serve the HexaShell console on loopback. Use SSH local forwarding for a remote worker."""

import argparse
import hmac
import json
import os
import re
import secrets
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from .launch import ROBOTS, ROOT, Runner
from .replay import Archive, analysis, snapshot

STATIC = Path(__file__).with_name("static")
ASSETS = {"index.html": "text/html", "board.js": "text/javascript", "style.css": "text/css"}


def serve(runner, patterns, port, access, report=None):
    runner.config["report"] = bool(report)
    archive = Archive(runner, patterns)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, data, status=200, mime="application/json"):
            if not isinstance(data, bytes):
                data = json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob:; "
                             "object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            self.end_headers()
            self.wfile.write(data)

        def route(self):
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            if not re.fullmatch(r"(?:localhost|127\.0\.0\.1)(?::\d+)?", host) or (origin and origin != "http://" + host):
                return self.send({"error": "仅允许本机访问"}, 403)
            path = urlsplit(self.path).path.removeprefix("/") or "index.html"
            if self.command == "GET" and path in ASSETS:
                return self.send((STATIC / path).read_bytes(), mime=ASSETS[path] + "; charset=utf-8")
            if not hmac.compare_digest(self.headers.get("Authorization", "").encode(), f"Bearer {access}".encode()):
                return self.send({"error": "请使用启动时生成的本机链接"}, 401)
            if self.command == "GET":
                if path == "api/config":
                    return self.send(runner.config)
                if path == "api/runs":
                    return self.send(archive.listing())
                if path == "api/report" and report:
                    return self.send(analysis(report))
                if match := re.fullmatch("api/runs/([a-f0-9]+)(?:/(.+))?", path):
                    key, image = match.groups()
                    if image:
                        return self.send(archive.image(key, image), mime="image/jpeg")
                    return self.send(snapshot(*archive.get(key)))
            elif self.command == "POST":
                size = int(self.headers.get("Content-Length", 0))
                if not 0 < size <= 16384 or self.headers.get_content_type() != "application/json":
                    return self.send({"error": "需要 JSON 请求"}, 400)
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("参数格式错误")
                if path == "api/runs":
                    return self.send({"id": runner.start(data)}, 201)
                if match := re.fullmatch("api/runs/([a-f0-9]{32})/stop", path):
                    runner.stop(match[1])
                    return self.send({"ok": True})
            return self.send({"error": "找不到记录"}, 404)

        def do_GET(self):
            try:
                self.route()
            except (BrokenPipeError, ConnectionResetError):
                pass
            except (KeyError, FileNotFoundError):
                self.send({"error": "记录尚未生成或已移走"}, 404)
            except ValueError as exc:
                self.send({"error": str(exc)[:180]}, 400)
            except Exception:
                self.send({"error": "请求失败，请检查部署环境和本机日志"}, 500)

        do_POST = do_GET

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--out", type=Path, default=ROOT / "results/board")
    parser.add_argument("--env", type=Path, default=Path(os.getenv("HEXASHELL_ENV", ROOT / "config/env.sh")))
    parser.add_argument("--records", action="append", default=[], help="quoted glob of existing episode directories")
    parser.add_argument("--analysis", type=Path, help="directory containing aggregate Dojo timing tables")
    parser.add_argument("--model", action="append", default=[])
    parser.add_argument("--skydive-model", action="append", default=[])
    parser.add_argument("--robot", action="append", choices=ROBOTS, default=[])
    parser.add_argument("--franka-sim", action="store_true", help="use a private kinematic FR3 simulator")
    parser.add_argument("--gpus", default="auto")
    parser.add_argument("--private-shm", action="store_true", help="private Linux mount namespace for RoboDojo")
    args = parser.parse_args()
    models = {m: "openai" for m in args.model or ["gpt-6.3-astra", "gpt-6.2-astra"]}
    models.update({m: "skydive" for m in args.skydive_model})
    if args.franka_sim:
        if "franka" in args.robot:
            parser.error("--franka-sim conflicts with --robot franka")
        from ..real.franka.server import build_service, serve as franka_server

        sim = franka_server(build_service(sim=True, rig_path=None, allow_motion=False), port=0)
        threading.Thread(target=sim.serve_forever, daemon=True).start()
        os.environ["FRANKA_URL"] = f"http://127.0.0.1:{sim.server_port}"
        os.environ.pop("FRANKA_TOKEN", None)
        args.robot.append("franka")
    runner = Runner(args.out, args.env, models, args.robot, args.gpus, args.private_shm)
    runner.config["franka_sim"] = args.franka_sim
    access = secrets.token_urlsafe(32)
    server = serve(runner, args.records, args.port, access, args.analysis)
    state = Path.home() / ".local/state/hexashell"
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    link = state / f"board-{server.server_port}.url"
    temp = state / secrets.token_hex(12)
    with os.fdopen(os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
        print(f"http://127.0.0.1:{server.server_port}/#{access}", file=f)
    temp.replace(link)
    print(f"HexaShell listening on 127.0.0.1:{server.server_port}. Private link in {link}", flush=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if runner.active:
            runner.stop(runner.active[0]["id"])
            while runner.active:
                threading.Event().wait(0.2)
        link.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
