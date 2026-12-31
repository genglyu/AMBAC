"""从登记的五机构型启动本地试飞场。默认只引用工作区的外观模型。"""

import argparse
import errno
import gzip
import re
import subprocess
import webbrowser
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit

from ambac.twin import ROOT, fleet

from .installation import build

HERE = Path(__file__).resolve().parent
RESULTS = ROOT / "results" / "flight"


def bundle(*, testing=False, portable=False, check=False):
    with TemporaryDirectory(prefix="ambac-orbit-") as tmp:
        folder = Path(tmp)
        data = folder / "installed.json"
        html = folder / "orbit.html"
        fleet.verify_sources()
        build(data, folder / "derived", fixtures=check)
        if check:
            subprocess.run(
                ["node", HERE / "installed.mjs", data, folder / "check.json"], cwd=ROOT, check=True
            )
        cmd = ["node", HERE / "build.mjs", data, html]
        if not portable:
            cmd.append("--linked")
        if testing:
            cmd.append("--test")
        subprocess.run(cmd, cwd=ROOT, check=True)
        return html.read_bytes()


def sources(html):
    names = {name.decode() for name in re.findall(rb'data-src="/([^"]+\.glb)"', html)}
    known = {}
    for line in fleet.CHECKSUMS.read_text().splitlines():
        digest, name = line.split("  ", 1)
        if name in names:
            known["/" + name] = (ROOT / name, digest)
    if len(known) != len(names) or not names:
        raise ValueError("试飞场引用的模型与登记不符")
    return known


def server(port=None, *, testing=False):
    """Serve only the in-memory game, registered assets and paired controls."""
    html = bundle(testing=testing)
    models = sources(html)
    zipped = gzip.compress(html, compresslevel=2, mtime=0)
    auxiliary = {
        "/AMBAC-paired.csv": "text/csv; charset=utf-8",
        "/orbit-comparison.html": "text/html; charset=utf-8",
    }

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            resource = urlsplit(self.path).path
            compressed = False
            if resource in ("/", "/orbit.html"):
                compressed = "gzip" in self.headers.get("Accept-Encoding", "")
                data = zipped if compressed else html
                mime = "text/html; charset=utf-8"
            elif resource in models:
                file, digest = models[resource]
                if not file.is_file() or file.is_symlink():
                    return self.send_error(404)
                data = file.read_bytes()
                if sha256(data).hexdigest() != digest:
                    return self.send_error(409, "Model changed since startup")
                mime = "model/gltf-binary"
            elif resource in auxiliary and (file := RESULTS / resource[1:]).is_file():
                data = file.read_bytes()
                mime = auxiliary[resource]
            elif resource == "/favicon.ico":
                self.send_response(204)
                return self.end_headers()
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            if compressed:
                self.send_header("Content-Encoding", "gzip")
            self.end_headers()
            if self.command != "HEAD":
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        do_HEAD = do_GET

    try:
        return ThreadingHTTPServer(("127.0.0.1", 8765 if port is None else port), Handler)
    except OSError as exc:
        if port is not None or exc.errno != errno.EADDRINUSE:
            raise
        return ThreadingHTTPServer(("127.0.0.1", 0), Handler)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, help="默认先试 8765，已占用则自动选空闲端口")
    parser.add_argument("--open", action="store_true", help="启动后打开默认浏览器")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="核对五机装配并试构建，不启动服务")
    mode.add_argument("--export", type=Path, help="显式导出独立离线页面，可在工作区外使用")
    options = parser.parse_args(args)
    if options.check:
        print("机体数", len(fleet.VEHICLES), "引用的机体与装备 GLB 数", len(sources(bundle(check=True))))
        return
    if options.export:
        if options.export.suffix.lower() != ".html" or options.export.exists():
            parser.error("请指定一个新的 .html 文件")
        page = bundle(portable=True)
        options.export.parent.mkdir(parents=True, exist_ok=True)
        with options.export.open("xb") as dest:
            dest.write(page)
        print(options.export.resolve())
        return
    with server(options.port) as httpd:
        url = f"http://127.0.0.1:{httpd.server_port}/"
        print(f"AMBAC 轨道试飞场  {url}", flush=True)
        if options.open:
            webbrowser.open(url)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
