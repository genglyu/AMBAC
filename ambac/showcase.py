"""Run the preselected 3-D experiments and build the viewer's trajectory pack."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

from .experiment import save_csv
from .mission import Options, Weights
from .spatial_export import DEST, orientation, replay, write_record
from .spin import mission_for

A = (17, -21, 33)
B = (23, -8, 6)
FAST = (0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Demo:
    name: str
    title: str
    note: str
    goal: tuple = A
    start: tuple = (0.0, 0.0, 0.0)
    mode: str = "auto"
    reset: bool = True
    weights: tuple = (1.0, 1.0, 1.0)
    cap: float = 1.0e5
    rate: float = 90.0
    refine: int = 36
    lock: bool = False
    spin: tuple = (0.0, 0.0, 0.0)
    fixed_axes: bool = False
    multistart: bool = False


def demos():
    yield Demo(
        "vector",
        "三轴协同 · 等权",
        "四肢屈伸，腕踝喷口协同制动。目标按偏航、俯仰、滚转输入，曲线显示机体系三轴角速度。",
    )
    yield Demo(
        "sprint",
        "三轴协同 · 时间优先",
        "只给时间计分。末端仍须同时满足目标姿态、停转和四肢复位。",
        weights=FAST,
    )
    yield Demo(
        "dry",
        "三轴转向 · 禁用喷口",
        "关闭喷口，通过连续的三维形变循环改变躯干朝向。每个循环结束时全部关节复位。",
        mode="ambac",
        weights=FAST,
    )
    yield Demo(
        "fixed",
        "三轴转向 · 仅用喷口",
        "腕踝四组喷口按当前力臂分配推力。四肢保持初始构型，关节保持力矩仍受限制。",
        mode="jets",
        weights=FAST,
    )
    yield Demo(
        "light",
        "三轴转向 · 节能优先",
        "降低推进剂权重，提高电机关节正功的权重。按相同姿态精度重新搜索。",
        weights=(0.1, 10.0, 1.0),
    )
    yield Demo(
        "save",
        "三轴转向 · 节省推进剂",
        "提高推进剂权重。所有喷口消耗都按推力模长计入，正向和反向喷射均需消耗推进剂。",
        weights=(10.0, 0.1, 1.0),
    )
    yield Demo(
        "locked",
        "三轴转向 · 固定肘膝",
        "保持肘膝为零，使用其余八个关节。与同目标的禁用喷口方案比较。",
        mode="ambac",
        lock=True,
        weights=FAST,
    )
    yield Demo(
        "free3",
        "三轴转向 · 允许屈肢停住",
        "允许手臂和腿停在不同构型。所有电机仍须停稳。后续动作要从这一构型重新规划。",
        reset=False,
        weights=FAST,
    )
    yield Demo(
        "power3",
        "三轴转向 · 强化关节",
        "扭矩上限提高到每个关节 1 MN·m，转速上限提高至 360°/s。关闭喷口。",
        mode="ambac",
        weights=FAST,
        cap=1.0e6,
        rate=360.0,
    )
    yield Demo(
        "bend",
        "屈肢停稳 · 单程",
        "保持四肢屈曲，关节速度和机体角速度同时归零。与下一项的复位动作比较。",
        B,
        mode="ambac",
        reset=False,
        weights=FAST,
    )
    yield Demo(
        "reset",
        "屈肢停稳 · 复位",
        "相同的目标姿态，要求肘膝和肩髋回到初始角度。只依靠内部力矩。",
        B,
        mode="ambac",
        weights=FAST,
    )
    yield Demo(
        "small",
        "屈肢停稳 · 快速协同",
        "允许四个喷口协助四肢，在完成转向的同时制动并复位。",
        B,
        mode="hybrid",
        weights=FAST,
    )
    yield Demo(
        "pole",
        "垂直朝向 · 俯仰 90°",
        "欧拉角在竖直朝向上并不唯一。姿态误差由相对四元数的最短旋转角给出。",
        (53, 90, 42),
        mode="hybrid",
        refine=20,
    )
    yield Demo(
        "inverted",
        "倒置 · 滚转 180°",
        "机头最终仍然朝前，机顶方向反转。只比较机头向量会把起点误判为终点。",
        (0, 0, 180),
        mode="hybrid",
        refine=20,
    )
    yield Demo(
        "transfer",
        "从非零姿态开始",
        "从偏航 −64°、俯仰 22°、滚转 8° 出发，控制器求解相对三维转动。",
        (52, -29, 68),
        (-64, 22, 8),
        mode="hybrid",
        refine=20,
    )

    yield Demo(
        "incoming",
        "带自旋接入 · 协同制动",
        "初始角速度为机体系 [2, −1, 3] °/s。喷口卸掉总角动量，四肢在制动期间协同转向。",
        mode="hybrid",
        spin=(2.0, -1.0, 3.0),
    )
    yield Demo(
        "incoming_jets",
        "带自旋接入 · 仅用喷口",
        "起始自旋和姿态目标不变，四肢保持伸直。比较喷口的消耗和关节正功。",
        mode="jets",
        spin=(2.0, -1.0, 3.0),
    )
    yield Demo(
        "axes",
        "六向固定喷口 · 协同等权",
        "每个腕踝上有六个不能偏转的喷口，合计供给上限 1 kN。关节动作会同时改变喷口的位置和指向。",
        mode="hybrid",
        fixed_axes=True,
    )
    yield Demo(
        "axes_fast",
        "六向固定喷口 · 快速协同",
        "把六向固定喷口的供给上限和耗量纳入动作搜索。用时优先，末端复位。",
        weights=FAST,
        mode="hybrid",
        fixed_axes=True,
    )
    yield Demo(
        "axes_lock",
        "六向固定喷口 · 固定肘膝",
        "保持肘膝伸直并重新优化，与六向固定喷口的协同等权动作比较。",
        mode="hybrid",
        lock=True,
        fixed_axes=True,
    )
    yield Demo(
        "axes_only",
        "六向固定喷口 · 仅喷口",
        "所有关节角度保持为零，喷口和躯干一起转动。权重均为一。",
        mode="jets",
        fixed_axes=True,
    )
    for name, title, fixed, speed, lock in [
        ("deep", "矢量喷口 · 多初值等权", False, False, False),
        ("deep_fast", "矢量喷口 · 多初值时间优先", False, True, False),
        ("axes_deep", "固定喷口 · 多初值等权", True, False, False),
        ("axes_deep_lock", "固定喷口 · 多初值固定肘膝", True, False, True),
        ("axes_deep_fast", "固定喷口 · 多初值时间优先", True, True, False),
    ]:
        yield Demo(
            name,
            title,
            "从四种动作幅度和四种喷射时长组合出 16 个初值，各做至多 64 步局部搜索。按同一损失函数重新选择。",
            mode="hybrid",
            fixed_axes=fixed,
            lock=lock,
            weights=FAST if speed else (1.0, 1.0, 1.0),
            refine=64,
            multistart=True,
        )


def produce(job):
    e, out = job
    opt = Options(
        Weights(*e.weights), e.mode, e.reset, e.cap, e.rate, e.refine, e.lock, e.fixed_axes, e.multistart
    )
    mission = mission_for(orientation(e.goal), orientation(e.start), opt, e.spin)
    run = mission.run(e.name, steps=2400)
    rec = write_record(out, run, mission)
    rec["input"] = asdict(e)
    rec["discarded"] = mission.rejections
    (out / "candidates").mkdir(exist_ok=True)
    save_csv(out / "candidates" / f"{e.name}.csv", [c.info() for c in mission.candidates])
    s = run.stats
    print(
        f"{e.name:<12} {s['mode']:<7} {s['duration_s']:7.3f} s   "
        f"{s['propellant_kg']:7.3f} kg   {s['positive_work_J'] / 1000:7.2f} kJ    "
        f"J {s['loss']:5.3f}   hold {s['hold_error_deg']:.3e}°",
        flush=True,
    )
    return rec, replay(run, e.title, e.note, e.goal)


def generate(jobs=6, out=DEST):
    out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        work = list(pool.map(produce, [(demo, out) for demo in demos()]))
    records, items = zip(*work, strict=True)
    save_csv(out / "summary.csv", [r["stats"] for r in records])
    (out / "plans.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )
    (out / "replay.json").write_text(
        json.dumps(items, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    )
    print(f"Verified {len(records)} SO(3) maneuvers")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--out", type=Path, default=DEST)
    generate(**vars(p.parse_args()))
