"""Optional loopback-only planner. The bundled index.html also works offline."""

import gzip
import json
import secrets
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

import numpy as np

from .mission import Options, Weights
from .spatial_export import NAMES, orientation, replay
from .spin import mission_for
from .twin.control.articulated import execute
from .twin.control.gate import ControlError

ROOT = Path(__file__).resolve().parents[1]
_BUSY = Lock()  # MuJoCo's Python callback is process global.


def solve(params):
    goal = params["goal"]
    start = params.get("start", [0.0, 0.0, 0.0])
    w = np.asarray(params.get("weights", [1.0, 1.0, 1.0]), dtype=float)
    cap = float(params.get("cap", 100))
    rate = float(params.get("rate", 90))
    refine = int(params.get("refine", 12))
    if (
        w.shape != (3,)
        or not np.isfinite(w).all()
        or w.max() > 100
        or w[2] < 0.01
        or not 0.1 <= cap <= 50000
        or not 1 <= rate <= 3600
        or not 0 <= refine <= 80
    ):
        raise ValueError("参数超出网页求解器范围，请检查权重、扭矩、转速与局部搜索次数。")
    opts = Options(
        Weights(*w.tolist()),
        params.get("mode", "auto"),
        bool(params.get("reset", True)),
        cap * 1000,
        rate,
        refine,
        bool(params.get("lock", False)),
        bool(params.get("fixed_axes", False)),
        bool(params.get("multistart", False)),
    )
    mission = mission_for(
        orientation(goal), orientation(start), opts, params.get("spin", [0.0, 0.0, 0.0])
    )
    selected = mission.run("run_" + secrets.token_hex(4))
    run, _ = execute(mission, selected, 1600, 2.0)
    return replay(run, "自定 · " + NAMES[run.stats["mode"]], requested=goal)


_MODEL_FILES = frozenset(
    "/results/origin/model/" + name
    for name in (
        "index.html",
        "RX-78-02.blend",
        "RX-78-02.glb",
        "RX-78-02-middle.blend",
        "RX-78-02-middle.glb",
        "front.png",
        "head.png",
        "middle-front.png",
        "middle-overview.png",
        "middle-reverse.png",
        "overview.png",
        "reverse.png",
        "threequarter.png",
        "underside.png",
        "README.md",
        "mesh.json",
        "middle.json",
    )
)


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content, mime):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        if (
            "gzip" in self.headers.get("Accept-Encoding", "")
            and len(content) > 1024
            and mime.startswith(("text/", "application/json"))
        ):
            content = gzip.compress(content, compresslevel=2)
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        try:
            self.wfile.write(content)
        except (ConnectionResetError, BrokenPipeError):
            pass

    def local(self):
        host = self.headers.get("Host", "")
        origin = self.headers.get("Origin")
        port = self.server.server_port
        return host in {f"127.0.0.1:{port}", f"localhost:{port}"} and (
            origin is None or origin == f"http://{host}"
        )

    def do_GET(self):
        if not self.local():
            self.send_error(403)
        elif self.path in (
            "/",
            "/index.html",
            "/results/divert/index.html",
            "/results/origin/index.html",
            "/results/feedback/index.html",
            "/results/route/index.html",
        ):
            file = ROOT / (self.path[1:] or "index.html")
            if not file.is_file():
                self.send_error(404)
                return
            page = file.read_bytes()
            page = page.replace(b'<html lang="zh-CN">', b'<html lang="zh-CN" data-planner="1">', 1)
            self.reply(200, page, "text/html; charset=utf-8")
        elif self.path in _MODEL_FILES or self.path in (
            "/results/directions/index.html",
            "/results/directions/quarter_turn.csv",
            "/results/directions/refine_36.csv",
            "/results/AMBAC-report.pdf",
            "/results/origin/AMBAC-flight.pdf",
            "/results/origin/report.html",
            "/results/origin/AMBAC-flight.mp4",
            "/results/origin/AMBAC-omni.mp4",
            "/results/origin/AMBAC-reversal.mp4",
            "/results/origin/omni/policy.csv",
            "/results/origin/omni/flights.csv",
            "/results/origin/omni/coupled.csv",
            "/results/origin/omni/stances.csv",
            "/results/origin/course/summary.csv",
            "/results/origin/course/tank/convergence.csv",
            "/results/origin/course/fixed/summary.csv",
            "/results/origin/boost/summary.csv",
            "/results/origin/retarget/verified.csv",
            "/results/origin/combined/summary.csv",
            "/results/origin/flights.csv",
            "/results/origin/branches.csv",
            "/results/origin/verification.csv",
            "/results/origin/release/summary.csv",
            "/results/origin/release/handover/summary.csv",
        ):
            resource = ROOT / self.path[1:]
            if resource.is_file():
                kind = {
                    ".csv": "text/csv; charset=utf-8",
                    ".pdf": "application/pdf",
                    ".mp4": "video/mp4",
                    ".png": "image/png",
                    ".glb": "model/gltf-binary",
                    ".blend": "application/octet-stream",
                    ".json": "application/json",
                    ".md": "text/markdown; charset=utf-8",
                    ".html": "text/html; charset=utf-8",
                }
                self.reply(200, resource.read_bytes(), kind[resource.suffix])
            else:
                self.send_error(404)
        elif self.path == "/favicon.ico":
            self.reply(204, b"", "image/x-icon")
        else:
            self.send_error(404)

    def do_POST(self):
        if not self.local():
            self.send_error(403)
            return
        if self.path not in ("/solve", "/origin", "/retarget", "/tracking", "/omni"):
            self.send_error(404)
            return
        if self.headers.get_content_type() != "application/json":
            self.send_error(415)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError("无效的请求大小")
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError("无效的请求内容")
            with _BUSY:
                if self.path == "/omni":
                    from .omni import web

                    result = web(data)
                elif self.path == "/tracking":
                    from .tracking import web

                    result = web(data)
                elif self.path == "/retarget":
                    from .switch_plan import web

                    result = web(data)
                elif self.path == "/origin":
                    from .origin_turn import web

                    result = web(data)
                else:
                    result = solve(data)
            from .origin_data import serial

            raw = json.dumps(
                result, ensure_ascii=False, separators=(",", ":"), allow_nan=False, default=serial
            )
            status = 200
        except (
            ControlError,
            ValueError,
            IndexError,
            TypeError,
            KeyError,
            OverflowError,
            AssertionError,
            FloatingPointError,
            np.linalg.LinAlgError,
        ) as e:
            raw = json.dumps(dict(error=str(e)), ensure_ascii=False)
            status = 422
        self.reply(status, raw.encode(), "application/json; charset=utf-8")


def serve(port=8765, open_browser=False, lab=False):
    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        addr = f"http://127.0.0.1:{server.server_port}/"
        if lab:
            addr += "results/origin/index.html"
        print(f"AMBAC  {addr}   按 Ctrl+C 停止", flush=True)
        if open_browser:
            webbrowser.open(addr)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
