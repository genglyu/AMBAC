"""Package the reproducible AMBAC state and transfer studies without mesh files."""

import argparse
import hashlib
import re
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parents[1]
TRIALS = ROOT / "results/twin/profiles"
DEST = ROOT / "AMBAC-state-solver.zip"
README = """# AMBAC 五机转姿、恢复、有线回收与持械机动

## 第四轮　RX-78-2 甩盾、复合回转和推进中取刀

[21 页研究报告](results/twin/profiles/ms/armed/report.pdf) · [离线阅读版](results/twin/profiles/ms/armed/report.html) · [参数、验收和复算](results/twin/profiles/ms/armed/README.md)

从[开锁与回撞](results/twin/profiles/ms/index.html#craft=rx78&view=armed&case=rifle&action=early&camera=latch&brake=1&t=7.58)、[最快的预握方案](results/twin/profiles/ms/index.html#craft=rx78&view=rush&case=oblique&turn=1.6&camera=hull&t=4.8)、[左肩握柄](results/twin/profiles/ms/index.html#craft=rx78&view=rush&case=powered&camera=rack&t=4.24)或[推进中抽刀](results/twin/profiles/ms/index.html#craft=rx78&view=rush&case=powered&camera=hull&t=6.68)进入回放。可比较 30、60 和 100 米处的用时、耗剂、正功与偏移。[近距方案](results/twin/profiles/ms/index.html#craft=rx78&view=rush&case=quick&camera=hull&gate=30&ready=1&t=7.236)会筛选在 30 米前完成配平的取刀动作。数值包已含简化模型、轨迹、图表与报告插图。重新检查原始外观或生成新的外观截图，需要在本机另备用户提供的 23 个解压文件。

## 第三轮　双手放出后的母机变向、机动回收与持械配平

[21 页研究报告](results/twin/profiles/ms/turn/report.pdf) · [离线阅读版](results/twin/profiles/ms/turn/report.html) · [参数、判据和复算命令](results/twin/profiles/ms/turn/README.md)

从[吉翁号机动回收](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=turn&t=22.2)、[临时改向](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=redirect&t=32)、[右手捕获](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=turn&camera=r&t=56.36)、[高达持握步枪](results/twin/profiles/ms/index.html#craft=rx78&view=gear&case=rifle&t=3)或[扎古持握火箭筒](results/twin/profiles/ms/index.html#craft=zaku&view=gear&case=launcher&t=3)进入回放。表格和轨迹可直接使用。

[收缆改向](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=inbound&metric=drive&t=26.8) · [左放右收](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=reserve&metric=drive&t=39.52) · [双手再展开](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=via&metric=bend&t=38.8) · [U15 的 20 秒变向](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=margin&metric=drive&t=38.8)

## 第二轮　肩甲联动、擦流与有线回收

[22 页研究增补](results/twin/profiles/ms/tether/report.pdf) · [离线阅读版](results/twin/profiles/ms/tether/report.html) · [五机制动与回收试验说明](results/twin/profiles/ms/tether/README.md)

从[高达举盾](results/twin/profiles/ms/index.html#craft=rx78&view=guard&case=ambac&t=4)、[扎古左足擦流](results/twin/profiles/ms/index.html#craft=zaku&view=trim&case=brief&t=0.56)、[吉翁号双手回收](results/twin/profiles/ms/index.html#craft=zeong&view=tether&case=dual&t=17.2)或[方案比较](results/twin/profiles/ms/index.html#craft=zeong&view=tether&case=cruise_far_1700)进入回放。策略表可调耗剂、时间、正功权重和对接余量。

## 首轮对照

[16 页研究报告](results/twin/profiles/ms/report.pdf) · [交互回放](results/twin/profiles/ms/index.html) · [数据和方法](results/twin/profiles/ms/README.md) · [求解器](results/twin/profiles/recovery/README.md)

解压后可直接用浏览器打开 results/twin/profiles/ms/index.html。力学图、自碰撞恢复、分离与喷流曲线均已内置。试验图和报告来自用户提供的模型。本包只含研究代码、简化力学模型、数值结果与平面图文，不含原始网格、贴图、重新装配的外观或私有预载页。

## 复跑

在解压的根目录使用已安装 Python 3.14 的环境。状态控制器执行时需要另行构建支持协议 0.2 和 Scope 1 的织翎接收器，并将 `WEFTLARK_REPLAY` 设为二进制文件路径。仅做数值推演可给 `ambac.twin.controller` 加 `--plan-only`。详见[控制流程和验证](docs/weftlark.md)。

```sh
python -m pip install -r requirements-dev.txt -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m pytest -q
ms=results/twin/profiles/ms
python -m ambac.twin.ms_armed --input "$ms/armed/rifle/throw/input.json" --output results/twin/custom/throw --numerical-only
python -m ambac.twin.ms_quick --rates-only --output results/twin/custom/rates
python -m ambac.twin.ms_turn --input "$ms/turn/reserve/large_308/input.json" --output results/twin/custom/turn --follow
python -m ambac.twin.feedback_flight "$ms/gear/recovery/rx78/rifle/lock/low/input.json" --output results/twin/custom/grip
python -m ambac.twin.feedback_flight "$ms/trim/zaku_reverse_brief/input.json" --output results/twin/custom/brief
python -m ambac.twin.ms_wire_study --only dual --refine --output results/twin/custom/wire
python -m ambac.twin.feedback_flight "$ms/examples/recover.json" --output results/twin/custom/recover
python -m ambac.twin.controller "$ms/examples/slew.json" --output results/twin/custom/slew
python -m ambac.twin.ms_release --input "$ms/examples/brace.json" --impulse 8000 --sides lr --output results/twin/custom/release.json
```

上述命令使用已有测点复算刚体动力学。有线试验未传入原网格时，strict_pass 和 brief_pass 为 null。原网格测量和验收需另备 test-MS-models.zip，步骤见研究增补的试验说明。报告与查看器均为预构建文件。解压后可先运行 `sha256sum -c SHA256SUMS`。检查外部压缩包可运行 `python scripts/state_bundle.py --verify /path/to/AMBAC-state-solver.zip`。

此版只带状态恢复与新机体复验相关的测试和历史基准。原项目中旧网页、视频与无关外观文件不在此包内。
"""


def members():
    for pat in (
        "requirements.txt",
        "requirements-dev.txt",
        "requirements-twin.txt",
        "pyproject.toml",
        "package*.json",
        "ambac/**/*.py",
        "ambac/twin/ms_points.json",
        "viewer/twin/ms/*",
        "scripts/ms_*.py",
        "scripts/ms_report.css",
        "scripts/ms_wire_report.css",
        "scripts/ms_turn_report.css",
        "scripts/ms_armed_report.css",
        "scripts/state_bundle.py",
        "scripts/study/recovery_baseline.py",
        "docs/weftlark.md",
        "examples/weftlark/*.json",
        "tests/test_weftlark_control.py",
        "tests/test_weftlark_evidence.py",
        "tests/test_twin_state*.py",
        "tests/test_twin_ms*.py",
    ):
        yield from ROOT.glob(pat)
    for sub in ("ms", "recovery", "assisted", "follow_on", "attitude"):
        for path in (TRIALS / sub).rglob("*"):
            if path.suffix in (".json", ".csv", ".md", ".npz", ".xml", ".urdf"):
                yield path
    for name in (
        "catalog.json",
        "dimensions.csv",
        "coordinates.csv",
        "departures/summary.json",
        "ms/index.html",
        "ms/report.pdf",
        "ms/report.html",
        "ms/tether/report.pdf",
        "ms/tether/report.html",
        "ms/turn/report.pdf",
        "ms/turn/report.html",
        "ms/armed/report.pdf",
        "ms/armed/report.html",
    ):
        yield TRIALS / name
    yield from (TRIALS / "ms/figures").glob("*.png")


def check(name):
    path = PurePosixPath(name)
    if (
        path.is_absolute()
        or set(path.parts) & {".local-study", "..", "assets", "node_modules", "__pycache__"}
        or path.suffix
        not in {
            ".csv",
            ".json",
            ".md",
            ".xml",
            ".urdf",
            ".npz",
            ".pdf",
            ".html",
            ".png",
            ".py",
            ".toml",
            ".txt",
            ".mjs",
            ".js",
            ".css",
        }
    ):
        raise ValueError(name)
    if path.suffix == ".png" and path.parent.as_posix() != "results/twin/profiles/ms/figures":
        raise ValueError(name)


def payload():
    yield "README.md", README.encode()
    for p in sorted(set(members())):
        name = p.relative_to(ROOT).as_posix()
        check(name)
        if p.resolve() != p or not p.is_file():
            raise ValueError(name)
        data = p.read_bytes()
        if name == "results/twin/profiles/ms/index.html" and (
            b'id="local-' in data or len(data) > 10_000_000
        ):
            raise ValueError("Refusing a private viewer")
        if name == "results/twin/profiles/ms/README.md" and "- 在当前研究工作区" in data.decode():
            s = data.decode()
            start = s.index("- 在当前研究工作区")
            end = s.index("- [不含网格的离线页]", start)
            s = (
                s[:start]
                + "- 独立数值包省略私有外观文件，原网格可按最后一节在本机另行导入。\n"
                + s[end:]
            )
            data = re.sub(r"(?m)^zipfile=.*$", 'zipfile="$PWD/test-MS-models.zip"', s).encode()
        yield name, data


def verify(path):
    with ZipFile(path) as z:
        names = z.namelist()
        if len(names) != len(set(names)):
            raise ValueError("Duplicate member")
        manifest = z.read("SHA256SUMS").decode().splitlines()
        if [r[66:] for r in manifest] + ["SHA256SUMS"] != names:
            raise ValueError("Incomplete manifest")
        for row in manifest:
            name = row[66:]
            check(name)
            if hashlib.sha256(z.read(name)).hexdigest() != row[:64]:
                raise ValueError(name)
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def build(path):
    with TemporaryDirectory(dir=path.parent) as tmp:
        temp = Path(tmp) / "results.zip"
        rows = []
        with ZipFile(temp, "w", allowZip64=True) as z:
            for name, data in payload():
                entry = ZipInfo(name)
                packed = Path(name).suffix in (".npz", ".pdf", ".png")
                z.writestr(
                    entry, data, compress_type=ZIP_STORED if packed else ZIP_DEFLATED, compresslevel=1
                )
                rows.append(f"{hashlib.sha256(data).hexdigest()}  {name}\n")
            z.writestr(ZipInfo("SHA256SUMS"), "".join(rows), compress_type=ZIP_DEFLATED)
        print(len(rows), "members, verifying", flush=True)
        stage = temp
        digest = verify(stage)
        stage.chmod(0o644)
        stage.replace(path)
    path.with_suffix(".zip.sha256").write_text(f"{digest}  {path.name}\n")
    print(path, path.stat().st_size, digest, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--verify", nargs="?", const=DEST, type=Path)
    args = p.parse_args()
    if args.verify:
        print(verify(args.verify))
    else:
        build(DEST)
