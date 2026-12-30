"""Record the installed 120 Hz pilots using preview.html in a qualified directory."""

import argparse
import base64
import json
import subprocess
from math import isclose
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .check_browser import start
from .comparison import compile_turns, read

HERE = Path(__file__).resolve().parent
FPS = 30
SCENES = [
    dict(
        key="zaku",
        name="扎古",
        detail="30° 右滚",
        axis=21,
        left=2,
        right=0,
        yaw=2.97,
        pan=0.36,
        pitch=-0.23,
        zoom=0.79,
        speed=1,
        note="两边同时起步。右侧能在摆肢时从足底喷射。",
    ),
    dict(
        key="ball",
        name="铁球",
        detail="30° 抬头",
        axis=10,
        left=0,
        right=1,
        yaw=1.89,
        pan=0.22,
        pitch=0.04,
        zoom=1.18,
        speed=1,
        note="综合模式兼顾能耗与路径。Shift 只比较预计停稳时间。",
    ),
    dict(
        key="oggo",
        name="食人魔",
        detail="30° 左滚与左转",
        axis=5,
        left=0,
        right=1,
        yaw=3.25,
        pan=-0.28,
        pitch=0.06,
        zoom=0.78,
        speed=1,
        note="同一复合转轴。转姿期间的额外位移不得超过 0.50 m。",
    ),
    dict(
        key="zeong",
        name="吉翁号",
        detail="30° 右滚",
        axis=21,
        left=3,
        right=0,
        yaw=2.72,
        pan=0.39,
        pitch=-0.24,
        zoom=0.74,
        speed=1,
        note="左侧锁定关节。右侧调整手臂，让手部喷口与裙甲喷口配合。",
    ),
    dict(
        key="rx78",
        name="高达",
        detail="90° 左转",
        axis=13,
        left=2,
        right=1,
        yaw=3.40,
        pan=-0.37,
        pitch=-0.16,
        zoom=0.71,
        speed=1,
        angle=90,
        window=60,
        note="大转角观察满 60 秒。黄线标记末端附加速率上限 0.05 m/s。",
    ),
]


def study(folder):
    fleet = read(folder / "installed.json")["vehicles"]
    summary, runs = compile_turns(folder, fleet)
    grid = summary["grid"]
    a, b = (grid["fleet"]["mixed-" + mode] for mode in ("normal", "fast"))
    assert a["attempts"] == a["settled"] == b["attempts"] == b["settled"]
    assert all(s["used_jets"] == s["concurrent"] for s in (a, b))
    weights = read(folder / "grid" / "zaku-mixed-normal.json")["weights"]
    return dict(
        weights=[weights[k] for k in ("time", "attitude", "work", "fuel")],
        summary=dict(
            base=a["mean_if_settled"],
            fast=b["mean_if_settled"],
            beats=grid["paired"][1],
            held=[a["concurrent"], b["concurrent"]],
            works=a["settled"],
            tries=a["attempts"],
        ),
    ), runs


def title(page, dest, encoder, preview, part, metadata):
    fn = (HERE / "analysis" / "titles.js").read_text()
    frames = (6 if part == "cover" else 10) * FPS
    cfg = dict(part=part, frames=frames, resolution=1 if preview else 2, **metadata)
    page.evaluate("(" + fn + "\n)", cfg)
    ids = [0, frames // 2, frames - 1] if part == "cover" else [0]
    if not preview and part == "cover":
        ids = range(frames)
    for i in ids:
        block = base64.b64decode(page.evaluate("(n)=>window.captureTitle(n)", i))
        if preview:
            (dest / f"{part}-{i:04d}.jpg").write_bytes(block)
        else:
            for _ in range(frames if part == "summary" else 1):
                encoder.stdin.write(block)
    return dict(key=part, frames=frames)


def check_scene(settings, expected, runs):
    # Match the browser to a separate, single-policy roll-out. The overlays
    # never receive the expected outcomes from the independent program.
    group = "long" if settings["angle"] == 90 else "grid"
    for r in expected:
        policy = r["mode"] + ("-fast" if r["fast"] else "-normal")
        row = runs[group]["runs"][settings["key"]][policy][settings["axis"]]
        for key, v in {
            "settled_s": r["settled_s"],
            "work_kJ": r["positive_J"] / 1000,
            "propellant_kg": r["equivalent_kg"],
            "loss": r["cost"],
            "deviation_deg": r["off_axis_deg"],
            "overlap_s": r["concurrent_s"],
            "peak_m": r["peak_m"],
            "final_m_s": r["dv_m_s"],
        }.items():
            assert v is row[key] or (
                v is not None and row[key] is not None and isclose(v, row[key], abs_tol=1e-8)
            ), (settings["key"], policy, key, v, row[key])


def scene(page, settings, dest, encoder, preview, runs):
    code = (HERE / "analysis" / "scene.js").read_text()
    # Both annotations are recomputed from a complete unsliced roll-out.
    # Labels cannot enter the controls.
    setup = """async (cfg) => {
        const init=CODE
        const info = await init(cfg)
        const a=info.expected[cfg.left], b=info.expected[cfg.right]
        const elapsed=a.settled_s-b.settled_s
        const mass=b.equivalent_kg-a.equivalent_kg
        const same = Math.abs(elapsed) < .0005
        const clock = same ? '两侧同时停稳。' :
          '右侧' + (elapsed > 0 ? '提前 ' : '晚 ') + Math.abs(elapsed).toFixed(3) + ' 秒停稳。'
        cfg.result = clock + (Math.abs(mass) < .0005 ? '两者等效耗剂相同。' :
          '右侧' + (mass > 0 ? '多用 ' : '少用 ') + Math.abs(mass).toFixed(3) + ' kg 等效推进剂。')
        return {...info, result: cfg.result}
    }"""
    info = page.evaluate(setup.replace("CODE", "(\n" + code + "\n)"), settings)
    check_scene(settings, info["expected"], runs)
    key = settings["key"]
    print(key, info["frames"], info["result"], flush=True)
    frames = info["frames"]
    if preview:
        ids = sorted({0, frames // 3, frames // 2, frames - 1})
    else:
        ids = range(frames)
    for i in ids:
        block = base64.b64decode(page.evaluate("(n)=>window.captureComparison(n)", i))
        if preview:
            (dest / f"{key}-{i:04d}.jpg").write_bytes(block)
        else:
            encoder.stdin.write(block)
    data = page.evaluate("()=>window.comparisonLog()")
    assert data["comparison"] == info["expected"]
    assert data["ticks"] == settings["window"] * 120
    assert all(x["overloads"] == 0 for x in data["comparison"])
    (dest / f"{key}.json").write_text(json.dumps(data, separators=(",", ":")))
    return dict(**settings, **info)


def shoot(page, folder, dest, preview, only):
    metadata, runs = study(folder)
    dest.mkdir(parents=True, exist_ok=False)
    encoder = None
    if not preview:
        encoder = subprocess.Popen(
            [
                "ffmpeg",
                "-nostdin",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "image2pipe",
                "-vcodec",
                "mjpeg",
                "-framerate",
                str(FPS),
                "-i",
                "pipe:0",
                "-threads",
                "6",
                "-c:v",
                "libx264",
                "-preset",
                "slow",
                "-crf",
                "16",
                "-vf",
                "scale=out_color_matrix=bt709:out_range=tv,format=yuv420p",
                "-color_primaries",
                "bt709",
                "-color_trc",
                "bt709",
                "-colorspace",
                "bt709",
                "-movflags",
                "+faststart",
                str(dest.parent / (dest.name + ".mp4")),
            ],
            stdin=subprocess.PIPE,
        )
    chapter = []
    try:
        if not only or "cover" in only:
            chapter.append(title(page, dest, encoder, preview, "cover", metadata))
        for i, case in enumerate(SCENES):
            if only and case["key"] not in only:
                continue
            settings = dict(angle=30, window=18, resolution=1 if preview else 2, number=i + 1)
            settings.update(case)
            chapter.append(scene(page, settings, dest, encoder, preview, runs))
        if not only or "summary" in only:
            chapter.append(title(page, dest, encoder, preview, "summary", metadata))
    finally:
        if encoder:
            encoder.stdin.close()
            assert encoder.wait() == 0
    (dest.parent / (dest.name + ".json")).write_text(
        json.dumps(dict(fps=FPS, chapters=chapter, **metadata), ensure_ascii=False, indent=2) + "\n"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("html", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--only", nargs="+", choices=["cover", "summary"] + [x["key"] for x in SCENES])
    args = parser.parse_args()
    errors = []
    with sync_playwright() as pw:
        browser = camera(pw)
        try:
            page = browser.new_page(viewport={"width": 1152, "height": 810})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(args.html.resolve().as_uri())
            start(page, False)
            assert page.evaluate("typeof flightTest==='object'"), "Use --test"
            shoot(page, args.html.resolve().parent, args.destination, args.preview, args.only)
            assert not errors, errors
        finally:
            browser.close()


if __name__ == "__main__":
    main()
