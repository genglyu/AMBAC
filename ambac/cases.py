"""Reproducible input plans, separate from recorded outputs."""

import json
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import brentq

from . import planner, policy
from .dynamics import MAX_THRUST, Plan, load_model
from .simulate import simulate


@dataclass(frozen=True)
class Case:
    plan: Plan
    title: str
    note: str
    target: float | None = 15
    cap: float = 100_000
    rate: float = 90
    steps: int = 3200

    @property
    def rig(self):
        return self.plan.motion if self.plan.motion in ("platform", "wheel") else "humanoid"

    def run(self):
        p = self.plan
        m = load_model(
            dt=p.duration / self.steps,
            platform=self.rig == "platform",
            wheel=self.rig == "wheel",
            torque_limit=self.cap,
        )
        run = simulate(m, p, np.deg2rad(self.rate))
        run.validate(
            self.target,
            closed=p.motion not in {"hold", "wheel"},
            stationary=p.mount != "main",
            inertial=p.mount not in {"main", "rigid"},
        )
        if p.name == "monotone" and np.diff(run.data["yaw"]).min() < -1e-7:
            raise AssertionError("Unexpected reversal in monotone turn")
        return run


def pure_plan(m, name, angle, rate=90):
    coeffs = policy.calibrate(m, policy.proposal(angle, m.nu == 2), angle)
    return policy.timed_plan(m, coeffs, name, np.deg2rad(rate))


def jet_only(m, angle, name):
    platform = m.nu == 2
    fn = planner.platform_prediction if platform else planner.predict
    gain = fn(m, 0, 0).jet_gain
    seconds = np.sqrt(np.deg2rad(abs(angle)) / (MAX_THRUST * gain))
    return Plan(
        name,
        float(seconds),
        mount="hull",
        force=float(np.sign(angle) * MAX_THRUST),
        motion="platform" if platform else "yaw",
    )


def platform_assist(m, goal=15, arm_goal=10):
    c = policy.calibrate(m, policy.proposal(arm_goal, True), arm_goal)
    candidate = planner.platform_candidate(
        m, goal, 0, 0, "hull", samples=4001, controls=tuple(c.ravel())
    )
    base = policy.timed_plan(m, c, "platform_mix", duration=candidate.plan("x").duration)
    return replace(base, mount="hull", force=candidate.force_scale / base.duration**2)


def cases():
    m = load_model()
    p = pure_plan(m, "limbs", 15)
    yield Case(p, "纯肢体转向", "双臂反向摆动，双腿在回摆时张开。关节复位、整机静止后仍保留转角。")
    yield Case(
        jet_only(m, 15, "jets"),
        "仅姿态喷口",
        "保持四肢不动。两个喷口最大推力各 1 kN，前半程加速，后半程反向制动。",
    )
    c = policy.proposal(15, False, hybrid=True)
    fast = policy.assist(m, 15, c, "hybrid")
    yield Case(
        fast,
        "腕部喷口协同",
        "腕部喷口沿水平切线成对喷射。关节动作贡献约 9.48°，喷射补足剩余转角，途中会回摆。",
    )
    yield Case(
        policy.assist(m, 15, c, "coast", duration=5.075, duty=0.35),
        "中段关机",
        "沿用快速协同的肢体动作，在中间 30% 的时间关闭喷口，两端增加推力。",
    )
    yield Case(
        policy.assist(m, 15, policy.proposal(20, False, hybrid=True), "economy", duration=6, duty=0.1),
        "短脉冲协同",
        "动作本身贡献约 13.26°。开头和结尾各喷射 0.6 秒，补足至 15°。",
    )
    poly = np.array(json.loads((policy.MODELS / "monotone.json").read_text()))
    yield Case(
        policy.assist(m, 15, poly, "monotone"),
        "全程同向",
        "限制途中回摆后，搜索选中了小幅摆臂和切向喷射。优势主要来自喷口力臂变化。",
    )
    yield Case(
        policy.assist(m, 15, c, "hull", mount="hull"),
        "肩部喷口协同",
        "与腕部方案使用同一关节路径，改在固定肩部施加力偶，重新计算动作时长和推力。",
    )
    yield Case(
        policy.assist(m, 15, c, "ankle", mount="ankle"),
        "踝部喷口协同",
        "双腿张开后踝部力臂变长，但起止时刻力臂很短。相同关节路径在此布局下更慢。",
    )
    yield Case(
        replace(fast, name="rigid", mount="rigid"),
        "腕部喷口未补偿",
        "只关闭腕部指向补偿，保持推力和时间不变。两侧的竖直分力叠加，造成质心漂移。",
        None,
    )
    b = float(planner.solve_swing(m, 15, 35))
    yield Case(
        Plan("manual", 9.24, b, 35),
        "手工设计动作",
        "肩关节和髋关节采用平滑三角函数。与学习动作使用同一质量、扭矩及速度上限。",
    )
    yield Case(
        Plan("reciprocal", 9.24, b, 0),
        "原路回摆",
        "只移除展腿动作。摆臂期间躯干明显旋转，回到原有构型时转角基本归零。",
        0,
    )
    yield Case(
        Plan("hold", 4, 50, motion="hold"),
        "单程摆臂",
        "双臂分别摆向前、后各 50° 并保持。此时躯干虽已停转，关节还没有复位。",
        None,
    )
    yield Case(
        pure_plan(m, "reverse", -15),
        "反向循环",
        "把纯肢体动作按时间倒放，再从静止积分一次，净偏航角变号。",
        -15,
    )
    yield Case(
        Plan("pitch", 10, 60, 45, motion="pitch"),
        "俯仰轴试验",
        "两臂同向摆动，同时让左右髋部前后屈伸。看侧面可观察另一根转轴上的净转角。",
        None,
    )
    yield Case(
        Plan("main", 2, mount="main", force=40000),
        "背部主推进",
        "两台主机沿机头方向推力合计峰值 80 kN，作用线高于质心。关机后仍在平移和俯仰。",
        None,
    )

    for name, cap, rate in [("strong", 1e6, 360), ("extreme", 1e7, 900)]:
        model = load_model(torque_limit=cap)
        yield Case(
            pure_plan(model, name, 15, rate),
            f"关节上限 ×{int(cap / 1e5)}",
            "保持相同的关节路径，同步提高扭矩和转速上限。净角接近不变，能量和峰值功率迅速增加。",
            cap=cap,
            rate=rate,
        )
    best = json.loads((policy.MODELS / "continuous.json").read_text())[0]
    if not best["valid"]:
        raise ValueError("No valid continuous trajectory")
    turn = Plan("turn", 3, cycles=best["cycles"], ramp=best["ramp"], fourier=tuple(best["coefficients"]))
    yield Case(
        turn,
        "3 秒连续转身",
        "连续扫过 8 个关节循环，只在整段起止时停下。考察理想刚体下的负载需求。",
        180,
        cap=5e7,
        rate=2000,
        steps=24000,
    )
    poly20 = policy.calibrate(m, policy.proposal(20, False), 20)
    yield Case(
        policy.timed_plan(m, poly20, "stop_go", cycles=9, duration=3),
        "3 秒分段转身",
        "串联 9 次 20° 动作，每次都从静止加速再停下。与连续转身对照峰值功率。",
        180,
        cap=5e7,
        rate=2000,
        steps=28800,
    )

    s = load_model(platform=True)
    yield Case(
        pure_plan(s, "platform", 15),
        "双关节机械臂",
        "两节机械臂携带 5 吨载荷。伸臂与屈肘改变惯量，关节归位后平台留下净转角。",
    )
    yield Case(
        platform_assist(s),
        "机械臂与喷口",
        "机械臂执行 10° 的动作，平台上的喷口对提供额外角冲量，再反向制动。",
    )
    yield Case(
        jet_only(s, 15, "platform_jets"),
        "平台仅用喷口",
        "机械臂锁定在折叠姿势。平台的偏航惯量不同于人形机体，喷口规格相同。",
    )
    b = brentq(lambda angle: planner.platform_prediction(s, angle, 90).geometric_deg - 15, 0, 72)
    yield Case(
        Plan("platform_manual", 17.12, b, 90, motion="platform"),
        "手工设计动作",
        "以五次多项式依次摆肩、展开、回摆、折叠。动作闭合，过程中有较大反摆。",
    )
    yield Case(
        Plan("platform_single", 15, 50, 0, motion="platform"),
        "只转动肩关节",
        "肘部保持折叠，单个肩关节有界往返。观察角度曲线，往返后朝向复原。",
        0,
    )
    yield Case(
        pure_plan(load_model(platform=True, torque_limit=1e7), "platform_high", 15, 900),
        "关节上限 ×100",
        "把同一条机械臂动作加快，并检查扭矩和转速上限。",
        cap=1e7,
        rate=900,
    )
    # Same stowed inertia and same time as the learned humanoid case.
    wheel = load_model(wheel=True)
    iz = wheel.body_inertia[:, 2].sum()
    turns = float(15 * iz / wheel.body("rotor").inertia[2])
    yield Case(
        Plan("wheel", p.duration, turns, motion="wheel"),
        "反作用轮",
        "总质量与初始偏航惯量和人形机体相同。转子相对壳体转过约 2.91 圈，结束时转速归零，转角不必复位。",
        rate=3600,
    )
