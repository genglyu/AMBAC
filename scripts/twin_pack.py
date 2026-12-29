"""Produce a self-contained study archive and a mesh-free numerical subset."""

import hashlib
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin"
AUTHORS = ("gundam-the-origin", "red-zaku")
FULL = """# AMBAC 五机机动实验

自定义航线执行需要支持协议 0.2 和 Scope 1 的织翎接收器。用 `WEFTLARK_REPLAY` 指定路径，或用 `--plan-only` 仅做推演。见[控制流程](docs/weftlark.md)。

[五机机设与 379 条回放](results/twin/profiles.html)　·　[全向加速度](results/twin/mobility.html)　·　[39 页技术报告](results/twin/AMBAC-twin.pdf)　·　[实验索引和重建命令](results/twin/README.md)

[五机参数工作簿](results/twin/profiles/AMBAC-five.xlsx)　·　[尺寸与来源](results/twin/profiles/dimensions.csv)　·　[关节与喷口坐标](results/twin/profiles/coordinates.csv)　·　[五机建模与假设](results/twin/profiles/README.md)　·　[无腿机体专项](results/twin/forms.html)

解压后直接打开 results/twin/profiles.html。每章的“三维回放”都可切换显示模式，所用外壳为工程示意。五机标定组有各自的几何、惯量和供给。原有的 [86 条双机飞行](results/twin/index.html) 采用统一的 18 米、60 吨、20 轴对照模型。两组结果分开使用。

[持握和抛盾](results/twin/equipment.html)　·　[后撤与地表动作](results/twin/operations.html)　·　[RX 骨架](results/twin/rx78/rigged.glb)　·　[扎古骨架](results/twin/zaku/rigged.glb)

安装 requirements-twin.txt 后，执行 `python -m ambac.twin.profile_attitude --vehicle ball --start 20 10 -45 --goal 137 -52 71 --output results/try` 可验证五机标定组的指定姿态。执行 `python -m ambac.twin.lab --open` 可在原双机对照中更改航线、姿势、损失权重与末端朝向。

仅收录工作区两台人形机的外观与署名。铁球、吉翁号和食人魔的第三方外观文件与本地静态对照页不随包发布。保留来源网址、测量值、几何检查、独立力学 URDF 以及重算代码。SHA256SUMS 可核对完整性。
"""
CORE = """# AMBAC 纯力学实验

自定义航线执行需要支持协议 0.2 和 Scope 1 的织翎接收器。用 `WEFTLARK_REPLAY` 指定路径，或用 `--plan-only` 仅做推演。见[控制流程](docs/weftlark.md)。

[五机参数工作簿](results/twin/profiles/AMBAC-five.xlsx)　·　[五机尺寸与来源](results/twin/profiles/dimensions.csv)　·　[关节及喷口坐标](results/twin/profiles/coordinates.csv)　·　[五机参数](results/twin/profiles/catalog.json)　·　[全向加速度](results/twin/profiles/fields.csv)

`results/twin/profiles/` 包含 rx78、zaku、ball、zeong、oggo 五个标定目录及 variants 下的对照组。各目录的 rig.json 给出 SI 参数、局部轴心、喷口反力轴、关节限位、假设与来源。机设只约束有出处的尺寸，比例取自投影图。RX-78-02 的质量和推进预算借用 RX-78-2。食人魔以收拢外包解释 11.6 × 14.7 × 7.8 米，展臂估算另列。姿控占总推力的 10% 是基准假设。吉翁号纯关节转向是扩展工况。

本包保留五套标定刚体以及旧对照组的 URDF、自由基座 MuJoCo 模型、解析质量与惯量、训练权重、数值代码和汇总数据。全部实验都不需要网格、贴图、GPU 或浏览器。外观导出、网页和原始回放在完整包中。

## 自定义实验

在本目录建立虚拟环境并安装依赖。已验证的环境为 Linux、Python 3.14.4。命令从解压后的根目录运行。

    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements-twin.txt
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    python -m ambac.twin.build --physics-only
    python -m ambac.twin --help
    python -m ambac.twin --vehicle rx78 --length 84 --moving --output results/test1
    python -m ambac.twin --vehicle zaku --variant kit --length 76 --side .47 --goal 17 -21 33 --output results/test2
    python -m ambac.twin --pure --goal 13 -8 3 --output results/test3
    python -m ambac.twin --vehicle zaku --length 60 --turns 1 --weights 1 .85 .65 --relax-time --output results/test4

以上试飞命令针对共同的双机对照，各自输出 custom.json 与 custom.npz。长度是质心航程。--goal 为惯性系绝对偏航、俯仰、滚转，采用内禀 ZYX，单位度。--pure 从单位朝向开始，不开喷口。--reset 要求四肢复位。--variant kit 是扎古足底改装，--stance deploy 用于途中展开至全向待机姿势并复位。

## 五机标定实验

    python -m ambac.twin.profile_attitude --vehicle zeong --start 20 10 -45 --goal 137 -52 71 --output results/try5
    python -m ambac.twin.profile_study --workers 8
    python -m ambac.twin.profile_exit --workers 8
    python -m ambac.twin.profile_attitude --workers 8

首行从任意静止朝向用姿控喷口转到绝对目标。其余命令重建加速度球面及 1° 小转角、后撤再全速转向、大角度与停姿试验。可改用 `oggo_deployed` 选择展臂工装。主算例汇总分别保存在 profiles/turns、departures、attitude 子目录。完整数值重建顺序见 `python scripts/twin_mobility.py --list`。

工作簿为计算完成后的快照。若需更新，另装 openpyxl 3.1.5 后执行 `python scripts/twin_tables.py`。

## 复算早期双机对照

    python -m ambac.twin.authority
    python -m ambac.twin.study
    python -m ambac.twin.sensitivity
    python -m ambac.twin.boost
    python -m ambac.twin.coverage

重训时先安装 requirements-train.txt，再顺序运行 python -m ambac.twin.teach、python -m ambac.twin.teach_slew、python -m ambac.twin.train 及 python -m ambac.twin.benchmark。已训练模型使用 NumPy 推理。各命令将覆盖对应数据。只进行自定义数值实验可以保留预计算的权重。

## 结果说明

[92 项基准](results/twin/summary.csv)　·　[63 项质量敏感性](results/twin/sensitivity.csv)　·　[全向推力证据](results/twin/authority.json)　·　[姿态目标](results/twin/orientations.json)　·　[模型测速](results/twin/learning/latency.json)

双机布局对照统一采用 18 m、60 t、20 轴、零重力和固定质量。反力轴是每个喷口框架的 +Z。推力、质量、力矩、阀响应和关节上限均为研究假设。等效耗剂为各阀标量冲量之和除以 220 × 9.80665，正机械功逐轴累计。损失 J 为总用时除以 30 s、耗剂除以 1000 kg、关节正功除以 300 kJ 三项的加权和。总用时包含推进结束后 3 s 修正，不含 2 s 全断控漂浮验收。

飞行记录 qpos 包含基座 xyz、四元数 wxyz 及 20 或 6 轴弧度，u 是各喷口推力，tau 是关节力矩。姿态停止试验从静止起步。位置、速度、角度及角速度在断控窗口内分别不得超过 0.1 mm、0.01 mm/s、0.001° 与 0.001°/s。几何检查逐积分帧进行，忽略相邻实体。所有结果都受质量分布、惯量、推力与反馈假设限制。
"""


def files(full):
    for folder in (ROOT / "ambac", ROOT / "ambac/twin", ROOT / "ambac/twin/control"):
        yield from folder.glob("*.py")
        yield from folder.glob("*.xml")
    for name in (
        "docs/weftlark.md",
        "scripts/study/route_control.py",
        "scripts/twin_mobility.py",
        "scripts/twin_tables.py",
        "requirements.txt",
        "requirements-twin.txt",
        "requirements-train.txt",
        "pyproject.toml",
    ):
        yield ROOT / name
    for f in OUT.rglob("*"):
        if not f.is_file() or f.is_symlink():
            continue
        rel = f.relative_to(OUT)
        if (
            rel.parts[0]
            not in (
                "rx78",
                "zaku",
                "flights",
                "learning",
                "payload",
                "mobility",
                "references",
                "operations",
                "profiles",
            )
            and len(rel.parts) > 1
        ):
            continue
        if any(x.startswith(".") or "rendering" in x for x in rel.parts):
            continue
        if len(rel.parts) == 1 and f.suffix not in (
            ".md",
            ".jpg",
            ".pdf",
            ".mp4",
            ".html",
            ".json",
            ".csv",
        ):
            continue
        if not full:
            if rel.parts[0] in ("rx78", "zaku"):
                key = rel.parts[0]
                if len(rel.parts) != 2 or f.name not in (key + ".urdf", key + ".xml", "rig.json"):
                    continue
            if f.name.endswith("_visual.urdf") or f.name == "appearance.json":
                continue
            essential = (
                rel.as_posix()
                in ("payload/balanced.npz", "operations/retreat/arc.npz", "profiles/AMBAC-five.xlsx")
                or f.name == "sphere.npz"
                or (rel.parts[0] == "learning" and f.suffix == ".npz")
            )
            if f.suffix not in (".csv", ".json", ".xml", ".urdf") and not essential:
                continue
        yield f
    if not full:
        return
    for name in AUTHORS:
        yield ROOT / "assets/sketchfab" / name / (name + ".glb")
    for pattern in (
        "viewer/twin/*",
        "scripts/twin*.py",
        "scripts/twin*.mjs",
        "tests/test_twin*.py",
        "requirements-dev.txt",
        "package-lock.json",
    ):
        for p in ROOT.glob(pattern):
            if p.is_file() and not p.stem.startswith(
                (
                    "reference",
                    "twin_reference",
                    "twin_landmarks",
                    "twin_static_check",
                    "twin_simplify",
                    "twin_ball_fit",
                )
            ):
                yield p


def bundle(full=True):
    out = ROOT / ("AMBAC-twin.zip" if full else "AMBAC-twin-core.zip")
    temp = out.with_suffix(".partial.zip")
    checks = []
    with ZipFile(temp, "w", ZIP_DEFLATED, compresslevel=4) as z:

        def add(name, data):
            checks.append(hashlib.sha256(data).hexdigest() + "  " + name)
            method = (
                ZIP_STORED if name.endswith((".jpg", ".mp4", ".npz", ".pdf", ".png")) else ZIP_DEFLATED
            )
            z.writestr(name, data, compress_type=method)

        add("README.md", (FULL if full else CORE).encode())
        if full:
            meta = json.loads((ROOT / "package.json").read_text())
            meta["scripts"]["build"] = meta["scripts"]["build:twin"]
            add("package.json", (json.dumps(meta, indent=2) + "\n").encode())
        for file in sorted(set(files(full))):
            add(file.relative_to(ROOT).as_posix(), file.read_bytes())
        z.writestr("SHA256SUMS", "\n".join(checks) + "\n")
    with ZipFile(temp) as z:
        assert z.testzip() is None
        assert len(z.namelist()) == len(set(z.namelist()))
        assert not any(
            n.startswith("assets/public-models/") or n.endswith((".stl", ".pmd")) for n in z.namelist()
        )
        for key in ("rx78", "zaku", "ball", "zeong", "oggo"):
            for stem in (key + ".xml", key + ".urdf", "rig.json"):
                assert f"results/twin/profiles/{key}/{stem}" in z.namelist()
        if not full:
            assert not any(n.endswith((".glb", ".obj", ".png", ".html", ".jpg")) for n in z.namelist())
    temp.replace(out)
    print(out.name, len(checks), round(out.stat().st_size / 1e6, 2), "MB", flush=True)


if __name__ == "__main__":
    bundle(False)
    bundle()
