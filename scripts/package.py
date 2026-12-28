"""Create and validate full project and compact simulation-only archives."""

import hashlib
import os
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (
    "README.md",
    "start.sh",
    "index.html",
    "pyproject.toml",
    ".gitignore",
    "requirements.txt",
    "requirements-dev.txt",
    "requirements-train.txt",
    "package.json",
    "package-lock.json",
)
DIRECTORIES = ("ambac", "models", "viewer", "tests", "scripts", "results")


def write(dest, parent, files):
    """Stream one source at a time and check every archived byte before replacing a ZIP."""
    hashes = []
    temp = dest.with_suffix(".tmp")
    with ZipFile(temp, "w", compression=ZIP_DEFLATED, compresslevel=6) as z:
        for relative, source in files.items():
            name = parent + "/" + relative
            if isinstance(source, bytes):
                content = source
                z.writestr(name, content)
            else:
                content = source.read_bytes()
                compression = (
                    ZIP_STORED if source.suffix in {".npz", ".mp4", ".png", ".pdf"} else ZIP_DEFLATED
                )
                z.write(source, name, compress_type=compression)
            hashes.append(f"{hashlib.sha256(content).hexdigest()}  {relative}\n")
        z.writestr(parent + "/SHA256SUMS", "".join(hashes))
    with ZipFile(temp) as z:
        manifest = z.read(parent + "/SHA256SUMS").decode().splitlines()
        assert len(manifest) == len(files) == len(z.namelist()) - 1
        for entry in manifest:
            expected, relative = entry.split("  ", 1)
            with z.open(parent + "/" + relative) as f:
                # Reading to EOF also causes ZipFile to check the CRC.
                if hashlib.file_digest(f, "sha256").hexdigest() != expected:
                    raise RuntimeError("Archive verification failed for " + relative)
        if "start.sh" in files:
            assert z.getinfo(parent + "/start.sh").external_attr >> 16 & 0o100
    os.replace(temp, dest)
    print(f"Verified {len(files)} files in {dest.name} ({dest.stat().st_size / 1e6:.1f} MB)", flush=True)


def build(dest=ROOT / "AMBAC-lab.zip"):
    files = [ROOT / name for name in SOURCE]
    for directory in DIRECTORIES:
        for path in sorted((ROOT / directory).rglob("*")):
            parts = path.relative_to(ROOT).parts
            if parts[:2] == ("results", "twin") and parts[2:] not in (
                ("forms.html",),
                ("AMBAC-forms.pdf",),
            ):
                continue
            if parts[:2] in (("viewer", "twin"), ("ambac", "twin")):
                continue
            if (
                parts[0] == "scripts"
                and path.name.startswith("twin")
                and path.name != "twin_appendix.py"
            ):
                continue
            if parts[0] == "tests" and path.name.startswith("test_twin"):
                continue
            if (
                path.is_file()
                and not path.is_symlink()
                and "__pycache__" not in parts
                and not any(p.startswith(".") for p in parts)
                and parts[:2] != ("results", "custom")
            ):
                files.append(path)
    archive = {f.relative_to(ROOT).as_posix(): f for f in files}
    # Keep the lab archive focused on the earlier experiments. The twin
    # package has its own playback stack, renderer, scripts and full records.
    doc = (ROOT / "README.md").read_text()
    note = (
        doc[: doc.index("## ")]
        + "五机独立标定和双机飞行实验另见 AMBAC-twin.zip。本包包含[三种无腿机体附录](results/twin/forms.html)。\n\n"
    )
    archive["README.md"] = (note + doc[doc.index("## 早期关节与载荷实验") :]).encode()
    write(dest, "AMBAC", archive)


def portable(dest=ROOT / "AMBAC-flight.zip"):
    source = ROOT / "results" / "origin"
    main = (source / "index.html").read_bytes()
    assert b"data-replay-only" in main
    main = main.replace(b'<html lang="zh-CN">', b'<html lang="zh-CN" data-replay-only>', 1)
    note = """AMBAC  零重力机动实验室

完整解压后，在浏览器中打开 index.html，选择实验主题和动作。拖动三维视角或时间轴，点击实测曲线可跳到相应时刻。
可先看 AMBAC-omni.mp4 的 60 秒全向机动，再看 AMBAC-reversal.mp4 的 30 秒掉头制动。AMBAC-flight.mp4 是综合回放。
报告 AMBAC-flight.pdf 和 report.html 含测量、对照与假设。第 15 至 22 页介绍肩部侧喷、姿势选择、控制和连续换向。data/omni/README.md 给出推导和数据说明。
data 目录是主要结果表。data/mobility/proof.md 给出单肢调姿的可达性推导，access.json 保存计算界限。反馈测试含未通过 0.001° 严格阈值的对照，valid 表示物理检查，arrived 另要求停姿通过。
此包提供离线回放。重新求解或训练请使用 AMBAC-lab.zip 完整工程，从其项目根目录启动 ./start.sh --lab。
"""
    files = {"index.html": main, "README.txt": note.encode()}
    for name in [
        "AMBAC-flight.pdf",
        "AMBAC-flight.mp4",
        "AMBAC-omni.mp4",
        "AMBAC-reversal.mp4",
        "report.html",
    ]:
        files[name] = source / name
    files["data/mobility/access.json"] = source / "mobility/access.json"
    proof = (source / "mobility/proof.md").read_text(encoding="utf8")
    files["data/mobility/proof.md"] = proof.replace("(../index.html#", "(../../index.html#").encode()
    omni = source / "omni"
    guide = (omni / "README.md").read_text(encoding="utf8")
    files["data/omni/README.md"] = guide.replace("(../", "(../../").encode()
    for mask in ("*.xml", "*.json", "maps/*.json", "flights/*.json", "*.png"):
        for path in sorted(omni.glob(mask)):
            files["data/" + path.relative_to(source).as_posix()] = path
    for path in sorted(source.rglob("*.csv")):
        if path.name == "predictions.csv" or (path.stat().st_size > 1_500_000 and path.parent != omni):
            continue
        files["data/" + path.relative_to(source).as_posix()] = path
    write(dest, "AMBAC-flight", files)


if __name__ == "__main__":
    portable()
    build()
