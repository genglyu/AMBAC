"""Optional local browser controls for the numerical twin experiment."""

import argparse
import json
import re
import secrets
import webbrowser
from http.server import ThreadingHTTPServer
from math import isfinite
from threading import Lock
from time import perf_counter

from ..server import Handler
from . import OUT, ROOT
from .__main__ import parser, run
from .control.gate import ControlError, record_rejection
from .export import frames

ARCHIVE = ROOT / "results" / "custom" / "twin"
_BUSY = Lock()
ID = re.compile(r"trial_[a-f0-9]{12}")


def inputs(parameters, folder):
    """Translate a bounded browser job to the same Namespace as the CLI."""
    if not isinstance(parameters, dict):
        raise ValueError("输入需要一个试飞配置")
    p = parameters.copy()

    def option(k, default, choices):
        x = p.pop(k, default)
        if x not in choices:
            raise ValueError("未知选项 " + k)
        return x

    def number(k, x, lo, hi):
        if type(x) not in (int, float) or not lo <= x <= hi or not isfinite(x):
            raise ValueError(k + " 超出范围")
        return x

    def triple(k, lo, hi):
        x = p.pop(k, None)
        if not isinstance(x, list) or len(x) != 3:
            raise ValueError(k + " 需要三个数值")
        return [number(k, y, a, b) for y, a, b in zip(x, lo, hi, strict=True)]

    def flag(k):
        x = p.pop(k, False)
        if type(x) is not bool:
            raise ValueError("无效开关 " + k)
        return x

    args = parser().parse_args([])
    args.output = folder
    args.reference_layout = flag("reference_layout")
    layout = option("layout", "rx78", ("rx78", "zaku", "kit"))
    args.vehicle = "zaku" if layout == "kit" else layout
    args.variant = "kit" if layout == "kit" else "native"
    mode = option("mode", "transfer", ("transfer", "arrival", "pure"))
    args.pure = mode == "pure"
    if "weights" in p:
        args.weights = triple("weights", [0.1, 0, 0], [5, 5, 5])
    if mode != "pure":
        args.length = number("length", p.pop("length", 60), 50.0, 112.0)
        args.turns = number("turns", p.pop("turns", 1), 1, 2)
        if type(args.turns) is not int:
            raise ValueError("转弯圈数需要整数")
        args.side = number("side", p.pop("side", 0.4), 0.2, 0.62)
        args.wave = number("wave", p.pop("wave", 0.08), -0.1, 0.14)
        args.bearing = number("bearing", p.pop("bearing", -20.0), -180.0, 180.0)
        args.climb = number("climb", p.pop("climb", 8.0), -90.0, 90.0)
        if "face" in p:
            args.face = triple("face", [-180] * 3, [180] * 3)
        args.shoulder_off = flag("shoulder_off")
        if "gimbal" in p:
            g = p.pop("gimbal")
            if not isinstance(g, list) or len(g) != 4:
                raise ValueError("需要两组喷口的角度与转速")
            args.gimbal = [number("偏角", x, 0, 35) for x in g[:2]] + [
                number("转速", x, 0.1, 180) for x in g[2:]
            ]
        else:
            args.fixed_nozzles = flag("fixed_nozzles")
        args.relax_time = flag("relax_time")
        args.optimize_vector = flag("optimize_vector")
        style = option("stance", "auto", ("auto", "moving", "ready", "omni", "deploy"))
        args.moving = style == "moving"
        if style in ("ready", "omni", "deploy"):
            args.stance = style
    if mode != "transfer":
        key = option("target", "goal", ("goal", "turn_vector"))
        setattr(args, key, triple("angles", [-180] * 3, [180] * 3))
        args.reset = flag("reset")
        args.optimize_turn = flag("optimize_turn")
        if "follow" in p:
            angles = p.pop("follow")
            if not isinstance(angles, list) or not 1 <= len(angles) <= 3:
                raise ValueError("后续转向需要 1 至 3 组目标")
            args.next_goal = []
            for target in angles:
                if not isinstance(target, list) or len(target) != 3:
                    raise ValueError("后续目标需输入三个角度")
                args.next_goal.append([number("后续角度", x, -180, 180) for x in target])
    if p:
        raise ValueError("试飞配置包含无关字段")
    return args


def load_replay(root, ident):
    if not ID.fullmatch(ident):
        raise ValueError("未知记录")
    folder = root / ident
    if not (folder / "custom.npz").is_file():
        raise FileNotFoundError(ident)
    record = frames(folder / "custom.npz")
    record["meta"]["id"] = ident
    settings = folder / "parameters.json"
    if settings.exists():
        record["meta"]["trial"] = json.loads(settings.read_text(encoding="utf-8"))
    return record


def solve(p, root=ARCHIVE):
    ident = "trial_" + secrets.token_hex(6)
    args = inputs(p, root / ident)
    start = perf_counter()
    try:
        s = run(args)
    except (ArithmeticError, ValueError, ControlError) as exc:
        if isinstance(exc, ControlError) or hasattr(exc, "execution"):
            record_rejection(args.output, exc, p)
        raise
    if not s["passed"]:
        raise ValueError("该动作未通过断控或几何验收。可改变航线或选择关节复位。")
    info = dict(parameters=p, elapsed_s=perf_counter() - start)
    (args.output / "parameters.json").write_text(
        json.dumps(info, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return load_replay(root, ident)


class TwinHandler(Handler):
    def result(self, status, payload):
        data = json.dumps(payload, separators=(",", ":"), allow_nan=False, ensure_ascii=False)
        self.reply(status, data.encode(), "application/json; charset=utf-8")

    def do_GET(self):
        if not self.local():
            self.send_error(403)
            return
        if self.path in ("/", "/index.html"):
            page = (OUT / "index.html").read_bytes()
            self.reply(
                200,
                page.replace(b'<html lang="zh-CN">', b'<html lang="zh-CN" data-live="1">', 1),
                "text/html; charset=utf-8",
            )
        elif (
            self.path
            in (
                "/equipment.html",
                "/mobility.html",
                "/operations.html",
                "/report.html",
                "/profiles.html",
                "/forms.html",
            )
            and (OUT / self.path[1:]).is_file()
        ):
            self.reply(200, (OUT / self.path[1:]).read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/favicon.ico":
            self.reply(204, b"", "image/x-icon")
        elif self.path.startswith("/trial/") and ID.fullmatch(self.path[7:]):
            try:
                record = load_replay(self.server.archive, self.path[7:])
                if not record["meta"]["passed"]:
                    raise FileNotFoundError()
            except FileNotFoundError:
                self.result(404, dict(error="找不到这次试飞"))
                return
            self.result(200, record)
        else:
            self.send_error(404)

    def do_POST(self):
        if not self.local() or self.headers.get_content_type() != "application/json":
            self.send_error(403)
            return
        if self.path != "/plan":
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 1 <= size <= 4096:
                raise ValueError("无效的配置长度")
            parameters = json.loads(self.rfile.read(size))
            if not _BUSY.acquire(blocking=False):
                self.result(409, dict(error="本地仿真器正在处理另一次试飞，请稍后再试。"))
                return
            try:
                self.result(200, solve(parameters, self.server.archive))
            finally:
                _BUSY.release()
        except (ValueError, ArithmeticError, RecursionError, ControlError) as e:
            self.result(422, dict(error=str(e)[:220]))
        except Exception:
            self.result(500, dict(error="本地求解失败，请在启动终端查看详细信息。"))
            raise


def create(port=0, archive=ARCHIVE):
    if not (OUT / "index.html").is_file():
        raise FileNotFoundError("此功能需要完整包中的 results/twin/index.html")
    server = ThreadingHTTPServer(("127.0.0.1", port), TwinHandler)
    server.archive = archive
    return server


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--open", action="store_true", dest="launch")
    args = ap.parse_args()
    with create(args.port) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print("AMBAC  " + url, flush=True)
        if args.launch:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
