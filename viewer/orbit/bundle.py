"""Build a local, self-contained flight kit from one qualified run."""

import argparse
import csv
import json
import os
import subprocess
import tempfile
from hashlib import sha256
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZIP_STORED, ZipFile

from .comparison import POLICIES, read
from .qualify import FLEET, HERE, sha
from .report import dashboard, forecast_trials, summarize

GUIDE = """AMBAC 轨道试飞场 · 五机离线仿真

先完整解压，保留两个网页在同一目录。使用支持 WebGL 2 的桌面浏览器打开。
打开 orbit-comparison.html 选机体、转轴和评价指标。点击格子查看实测轨迹的代价。
白线标记左侧方案确实同时摆肢和喷射且停稳的方向。点「下一项联合动作」可逐个查看。
「改变损失权重」给已飞完的八种策略重评分。选「按此权重试飞」，再按 Y 重新求解。
也可直接打开 orbit.html，按 H 设置权重、漂移容差和键位。链接带入的参数只用于本页。

试飞建议
· 扎古，绕 (1,0,0) 转 30°。看足底喷射、手脚的运动、额外位移和制动。
· 高达，绕 (0,0,1) 转 90°，观察 60 秒。对照纯肢体和联合动作。
· 铁球，绕 (1,0,0) 转 30°，只计正功。比较角度达标与附加速度达标时刻。
· 「感知试飞」里试一次缺臂或载荷变化。标称参数、估计参数和模拟真值分开显示。

默认键位
W A S D 按镜头坐标平移，空格上升，Ctrl 下降，鼠标瞄准，Q E 滚转。
按住右键环视，按住左键稳停，F 收姿，C 定位，B 切换纯 AMBAC。
T 换装，高达短按 G 松盾，长按尝试后抛。Esc 暂停，R 重新开始。
Y 转姿测试。Shift + Y 只按预计用时选可行转姿。
持续平移时 Shift 在侧偏容差内追求沿目标方向的增速，无法满足时会提示最近方向。

评分和读表
默认权重为停稳时间 50%、偏离目标姿态路径 20%、关节正功 15%、等效推进剂 15%。
四项分别以 3 秒、30°、全身关节上限工作 1 秒、理想加速 1 m/s 所需耗剂归一化。
全身和单关节功率上限取发电功率的 80% 和 50%。起动等力矩区假设最多 5°。
不装动量轮。推进剂按假设比冲 2,000 秒换算，未实时扣减质量。允许保留新关节角。
转姿默认附加位移峰值 ≤ 0.50 m。角差 ≤ 0.5°、转速 ≤ 0.5°/s 和附加速度 ≤ 0.05 m/s
必须同时满足至观察窗末尾至少 0.5 秒，按这一段的起点计时。各输入共用一对空间容差。
仿真按 120 Hz 步进。所得时间为仿真秒数，未验证真实机体。关阀会保留已有动量。
onset_s 记录起转，angular_entry_s 记录角度与转速达标，settled_s 再计入制动。
未完成时停稳时间为空。loss 为实测默认综合损失，review_loss 采用重评分权重。
overlap_s 为关节运动与喷射重叠的时长。允许协同的解也可以只摆肢或只喷射。

文件
orbit-comparison.mp4 是五机分屏试飞，zaku-exchange.mp4 是肩扛火箭炮与热能斧换装。
flight.json 为验收摘要。overview 合并六组不同请求，每项等权。CSV/ 下的 paired 将同请求的六种方案排在一行。
mixed、pure、fixed 各指允许协同、关阀和锁定关节，normal 是综合，fast 是 Shift。
grid、practice、held 分别为 30° 标准、开发和新轴组，
middle、novel、long 分别为 60°、75° 新轴和 90°。weights 为八组权重对照，
其中 130 行默认策略复用 grid。trial_weight_* 是选解用的权重，weight_* 是重新评分用的权重。
move 记录平移和换向。interpolation 单独列出吉翁号的 128 组检验，比较两种摆肢时间预测与独立飞行。
SHA256SUMS 可供核对文件。
"""


def tables(folder, details):
    for name, block in details.items():
        path = folder / "figs" / f"AMBAC-{name}.csv"
        expected = {
            (key, policy, i): row
            for key, strategies in block["runs"].items()
            for policy, rows in strategies.items()
            for i, row in enumerate(rows)
        }
        if name == "weights":
            for key in FLEET:
                for i, row in enumerate(details["grid"]["runs"][key]["mixed-normal"]):
                    expected[key, "mixed-normal", i] = row
        with path.open(encoding="utf-8-sig", newline="") as stream:
            for row in csv.DictReader(stream):
                assert row["group"] == name
                i = int(row["axis_id"])
                assert [float(row[k]) for k in "xyz"] == block["axes"][i]
                ref = expected.pop((row["vehicle"], row["policy"], i))
                for k, v in ref.items():
                    if v is None:
                        assert row[k] == ""
                    elif isinstance(v, (str, bool)):
                        assert row[k] == (str(v).lower() if isinstance(v, bool) else v)
                    else:
                        assert float(row[k]) == v
        assert not expected
        yield path
    path = folder / "figs/AMBAC-move.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
        assert len(rows) == 70 and {r["vehicle"] for r in rows} == set(FLEET)
    yield path


def write_csv(path, data):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)
    return path


def paired(report, details, destination):
    data = []
    for group in report["overview"]["groups"]:
        block = details[group]
        for key in FLEET:
            for i, (x, y, z) in enumerate(block["axes"]):
                row = dict(
                    group=group,
                    vehicle=key,
                    angle_deg=block["angle"],
                    axis_id=i,
                    x=x,
                    y=y,
                    z=z,
                    window_s=block["window"],
                )
                for policy in POLICIES:
                    trial = block["runs"][key][policy][i]
                    for metric in (
                        "first_solver",
                        "settled_s",
                        "overlap_s",
                        "deviation_deg",
                        "work_kJ",
                        "propellant_kg",
                        "loss",
                        "peak_m",
                        "final_m_s",
                    ):
                        row[policy.replace("-", "_") + "_" + metric] = trial[metric]
                data.append(row)
    assert len(data) == report["overview"]["requests"]
    return write_csv(destination / "AMBAC-paired.csv", data)


def interpolation(folder, destination):
    path = destination / "AMBAC-interpolation.csv"
    data = []
    for seed, row in forecast_trials(folder):
        data.append(
            dict(
                seed=seed,
                vehicle="zeong",
                angle_deg=row["degrees"],
                x=row["axis"][0],
                y=row["axis"][1],
                z=row["axis"][2],
                nearest_s=row["nearest_s"],
                interpolated_s=row["interpolated_s"],
                **{
                    f"{policy}_{k}": v
                    for policy in ("pure", "normal", "fast")
                    for k, v in row[policy].items()
                },
            )
        )
    return write_csv(path, data)


def movie(path, frames):
    streams = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-of",
                "json",
                "-show_streams",
                path,
            ]
        )
    )["streams"]
    (video,) = streams
    assert video["codec_name"] == "h264" and video["avg_frame_rate"] == "30/1"
    assert (video["width"], video["height"], int(video["nb_frames"])) == (1920, 1080, frames)
    subprocess.run(
        ["ffmpeg", "-nostdin", "-xerror", "-v", "error", "-i", path, "-f", "null", "-"], check=True
    )
    return path


def bundle(folder, output):
    report, details = summarize(folder)
    assert read(folder / "flight.json") == report
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        temp = Path(scratch)
        board = folder / "orbit-comparison.html"
        dashboard(report, details, temp / board.name)
        assert sha(board) == sha(temp / board.name)
        media = folder / "movies"
        chapters = read(media / "orbit-comparison.json")["chapters"]
        assert [x["key"] for x in chapters] == [
            "cover",
            "zaku",
            "ball",
            "oggo",
            "zeong",
            "rx78",
            "summary",
        ]
        recordings = [media / "orbit-comparison" / (key + ".json") for key in FLEET]
        subprocess.run(
            [
                "node",
                HERE / "verify_log.mjs",
                folder / "installed.json",
                *recordings,
                media / "zaku-exchange.json",
            ],
            check=True,
        )
        files = [
            folder / "orbit.html",
            board,
            folder / "flight.json",
            movie(media / "orbit-comparison.mp4", sum(c["frames"] for c in chapters)),
            movie(media / "zaku-exchange.mp4", 750),
            *tables(folder, details),
            interpolation(folder, temp),
            paired(report, details, temp),
        ]
        guide = temp / "README.txt"
        guide.write_text(GUIDE, encoding="utf-8-sig")
        checks = {}
        path = temp / "flight.zip"
        with ZipFile(path, "x") as z:
            for f in [guide, *files]:
                name = "CSV/" + f.name if f.suffix == ".csv" else f.name
                checks[name] = sha(f)
                z.write(f, name, compress_type=ZIP_STORED if f.suffix == ".mp4" else ZIP_DEFLATED)
            z.writestr("SHA256SUMS", "".join(f"{digest}  {key}\n" for key, digest in checks.items()))
        with ZipFile(path) as z:
            for key, digest in checks.items():
                assert sha256(z.read(key)).hexdigest() == digest
        os.replace(path, output)
    print(output, output.stat().st_size, sha(output))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    bundle(args.folder, args.output)
