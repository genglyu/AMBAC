"""Three-dimensional evidence plates for disturbance, load and support comparisons."""

import numpy as np

from scripts.conference.media import FILM, OUT, ROOT, read


def point(z, t, field="com"):
    return [float(np.interp(t, z["t"], x)) for x in zip(*z[field], strict=True)]


def responses():
    for name in ("tow", "push", "weak-damping"):
        z = read(OUT / f"replay/response-{name}.json")
        t = z["t"][-1]
        yield (
            name,
            dict(
                key="rx78",
                mode="line",
                which=name,
                time=t,
                w=768,
                h=802,
                span=23,
                fit=True,
                axis=[0.24, -1, 0.29],
                ortho=True,
            ),
        )
    for tag, key, times in (
        ("unsafe", "ball", [4.52, 5.055]),
        ("guard", "ball", [5.055]),
        ("refit", "ball", [4.195]),
        ("between", "zeong", [4.7675]),
        ("forearm", "ball", [10.94]),
        ("single", "zeong", [0, 2, 4, 6, 8, 17, 33, 53, 72, 88.48]),
    ):
        for i, t in enumerate(times):
            axis = (
                [1.35, -1, 0.4]
                if key == "zeong"
                else [0.52, -1, 0.23]
                if tag == "forearm"
                else [0.55, 1, 0.3]
            )
            yield (
                f"{tag}-{i}",
                dict(
                    key=key,
                    which="observed-" + tag,
                    time=t,
                    w=830,
                    h=850,
                    mechanics=True,
                    axis=axis,
                    ortho=True,
                    fit=tag != "single",
                    span=30 if tag == "single" else 26,
                    target=[1, 0, 0.5],
                ),
            )
    for key in ["rx78", "zaku", "ball", "zeong", "oggo"]:
        yield (
            "body-" + key,
            dict(key=key, w=660, h=676, fit=True, ortho=True, mechanics=True, axis=[1, -1, 0.39]),
        )


def jumps():
    for key in ("rx78", "zaku"):
        z = read(OUT / f"replay/{key}-lunar.json")
        a = z["summary"]
        for i, t in enumerate(
            (0, 3.16, a["takeoff_s"], a["apex_s"], a["touchdown_s"], 7.45, z["t"][-1])
        ):
            yield (
                f"{key}-moon-{i}",
                dict(
                    key=key,
                    time=t,
                    mode="ground",
                    which="lunar",
                    axis=[1.2, -0.65, 0.23],
                    target=[0.5, 0, 10],
                    ortho=True,
                    w=626,
                    h=834,
                    span=24,
                ),
            )
    for key in ("rx78", "zaku"):
        for item in ("rifle", "launcher"):
            name = key + "-" + item
            z = read(ROOT / f"results/motion/armed/{name}.json")
            for i, t in enumerate([3.21, 3.68, 4.10, 4.615, 5.49, 5.74, 6.25, 8.0, 12.42]):
                if item == "launcher" and i not in (3, 5, 7):
                    continue
                p = point(z, t)
                yield (
                    f"{name}-{i}",
                    dict(
                        key=key,
                        time=t,
                        mode="ground",
                        which=item,
                        axis=[0.29, -1, 0.12],
                        target=[p[0] + (2.2 if key == "zaku" else 1), p[1], p[2] - 0.6],
                        ortho=True,
                        w=816,
                        h=828,
                        span=25.5,
                    ),
                )
            for i in (0, 1):
                t = 5.56 if i == 0 else 8.0
                p = point(z, t)
                yield (
                    f"{name}-detail-{i}",
                    dict(
                        key=key,
                        time=t,
                        mode="ground",
                        which=item,
                        axis=[0.21, -1, 0.14],
                        target=[p[0] + 1, p[1], p[2] + 3.7],
                        ortho=True,
                        w=1024,
                        h=706,
                        span=11.75,
                        detail=True,
                    ),
                )


def escape():
    for key in ("spin_on", "spin_off"):
        for i, t in enumerate([0, 6, 12, 16.36]):
            yield (
                f"{key}-{i}",
                dict(
                    key="mech-" + key,
                    time=t,
                    axis=[1, -1, 0.26],
                    target=[0, 0, -1.25],
                    ortho=True,
                    w=624,
                    h=680,
                    span=26,
                ),
            )
    for key in ("powered", "draw"):
        z = read(FILM / "replay/rx78.json")["latest"]["rush"][key]
        for i, t in enumerate([0, 0.56, 1.5, 3.72, 4.24, 5.36, 6.68, 7.2, z["summary"]["t60"]]):
            if key == "draw" and i != 7:
                continue
            p = point(dict(t=z["t"], com=z["tracks"][0]), t)
            yield (
                f"{key}-{i}",
                dict(
                    key="rx78",
                    which=key,
                    time=t,
                    mode="rush",
                    target=p,
                    axis=[0.5, 1, 0.76],
                    ortho=True,
                    fit=True,
                    w=826,
                    h=827,
                    span=30,
                ),
            )
    for name in ("turn", "barrel", "axial"):
        z = read(OUT / f"replay/route-{name}.json")
        for i, t in enumerate((0, 6.5, 13, 19.5, 26) if name == "turn" else (8, 12, 16, 20, 24)):
            p = point(z, t)
            yield (
                f"{name}-{i}",
                dict(
                    key="rx78",
                    mode="space",
                    which=name,
                    time=t,
                    w=756,
                    h=768,
                    span=26 if name == "turn" else 43,
                    axis=[0.33, -1, 0.46] if name == "turn" else [-1, -0.4, 0.24],
                    ortho=True,
                    target=p,
                ),
            )


def incidents():
    for i, t in enumerate((0, 0.020, 0.030, 0.080)):
        yield (
            f"internal-{i}",
            dict(
                key="zeong",
                which="hit",
                time=t,
                w=840,
                h=810,
                mechanics=True,
                axis=[1, 1.15, 0.37],
                ortho=True,
                fit=True,
                target=[0, 0, 0],
                span=26,
            ),
        )
    for i, t in enumerate((0, 1.13, 2.36, 5.32, 9.72)):
        yield (
            f"out-{i}",
            dict(
                key="zeong",
                which="observed-impact",
                time=t,
                w=832,
                h=831,
                axis=[1, 0.9, -0.32],
                ortho=True,
                fit=True,
                target=[0, 0, 0],
                span=30,
            ),
        )


def freefall():
    for _i, key in enumerate(("zero", "moon", "earth")):
        yield (
            key,
            dict(
                key="rx78",
                which="observed-fall-" + key,
                time=1.28,
                w=710,
                h=1060,
                axis=[0.95, -0.65, 0.21],
                ortho=True,
                span=31,
                target=[0, 0, -5.3],
            ),
        )
    for i, t in enumerate((3.29, 3.68, 4.21, 4.61, 5.02, 5.490, 5.78, 6.17, 8.1, 12.62)):
        z = read(ROOT / "results/motion/armed/rx78-rifle.json")
        p = point(z, t)
        yield (
            f"profile-{i}",
            dict(
                key="rx78",
                which="rifle",
                mode="ground",
                time=t,
                w=1510,
                h=1146,
                axis=[0.024, -1, 0.016],
                ortho=True,
                span=26.0,
                target=[p[0] + 0.87, p[1], 11.7],
            ),
        )
    for i, t in enumerate((3.681, 4.607, 5.481, 6.06975, 6.285)):
        z = read(OUT / "replay/zaku-launcher-follow.json")
        p = point(z, t)
        yield (
            f"follow-{i}",
            dict(
                key="zaku",
                which="launcher-follow",
                mode="ground",
                time=t,
                w=1356,
                h=926,
                axis=[0.27, -1, 0.071],
                ortho=True,
                span=27.0,
                target=[p[0] + 2.1, p[1], 11.7],
            ),
        )


GROUPS = {
    "responses": responses,
    "jumps": jumps,
    "escape": escape,
    "incidents": incidents,
    "freefall": freefall,
}


def investigations():
    yield (
        "pause",
        dict(
            key="zeong",
            which="observed-skipped",
            time=85.19,
            w=1068,
            h=958,
            axis=[1, -0.32, 0.25],
            ortho=True,
            mechanics=True,
            fit=True,
            span=35,
            target=[1, 0, 0.5],
        ),
    )
    for method in ("shared", "learned"):
        key = "observed-order-" + method
        times = [4, 10, 14.08]
        for i, t in enumerate(times):
            yield (
                f"order-{method}-{i}",
                dict(
                    key="ball",
                    which=key,
                    time=t,
                    w=624,
                    h=604,
                    axis=[0.6, -1, 0.38],
                    ortho=True,
                    mechanics=True,
                    fitTimes=times,
                    span=17,
                    target=[0, 0, 0],
                    fill=0.89,
                ),
            )


GROUPS["investigations"] = investigations


def rulers():
    """All five outlines at one scale. Orthographic view down the +Y axis."""
    for key in ("rx78", "zaku", "ball", "zeong", "oggo"):
        for view in ("shell", "body"):
            yield (
                f"{view}-{key}",
                dict(
                    key=key,
                    which="rated",
                    time=0.0,
                    w=984,
                    h=984,
                    axis=[0, -1, 0],
                    span=28,
                    target=[5 if key == "ball" else 0, 0, 0],
                    ortho=True,
                    mechanics=view == "body",
                ),
            )


GROUPS["rulers"] = rulers


def limits():
    z = read(OUT / "replay/observed-vertical.json")
    for i, t in enumerate(z["t"]):
        yield (
            f"vertical-{i}",
            dict(
                key="rx78",
                which="observed-vertical",
                time=t,
                ortho=True,
                axis=[0.42, -1, 0.15],
                target=z["com"][i],
                w=630,
                h=840,
                span=25,
                thrust=False,
            ),
        )
    for j, key in enumerate(("time", "fuel", "load", "work")):
        z = read(FILM / "replay" / f"mech-{key}.json")
        times = (0, z["end"] * 0.5, z["end"])
        for i, t in enumerate(times):
            yield (
                f"reset-{j}-{i}",
                dict(
                    key="mech-" + key,
                    time=t,
                    ortho=True,
                    w=648,
                    h=648,
                    axis=[1, -0.7, 0.31],
                    fitTimes=list(times),
                    fill=0.88,
                ),
            )
    for i, t in enumerate((0, 20.2, 32, 53.28, 56.36, 62.68)):
        yield (
            f"wire-{i}",
            dict(
                key="zeong",
                mode="turn",
                which="turn",
                time=t,
                ortho=True,
                w=900,
                h=839,
                axis=[1.35, -0.2, 0.5],
                fit=True,
                fill=0.91,
                fixed=True,
                at=[0, 0, 0],
            ),
        )


GROUPS["limits"] = limits

def learning():
    for i, t in [(3, 1.4), (89, 2.12), (233, 1.2)]:
        yield (
            f"push-{i}",
            dict(
                key="rx78",
                mode="line",
                which=f"learning-{i}-transfer",
                time=t,
                w=900,
                h=990,
                span=23,
                fit=True,
                axis=[0.2, -1, 0.33],
                ortho=True,
            ),
        )
    for i in [30, 45]:
        for method in ["closest", "transfer"]:
            name = f"observed-skill-nearby-{i}-{method}"
            meta = read(OUT / f"replay/{name}.json")
            times = [0.0, 4, 8, 12, round(meta["summary"]["time"], 2)]
            if i == 45 and method == "transfer":
                times[4:4] = [16, 20, 24]
            for j, t in enumerate(times):
                yield (
                    f"arm-{i}-{method}-{j}",
                    dict(
                        key="ball",
                        which=name,
                        time=t,
                        w=660,
                        h=600,
                        axis=[0.6, -1, 0.38],
                        ortho=True,
                        mechanics=True,
                        fitTimes=times,
                        span=17,
                        target=[0, 0, 0],
                        fill=0.88,
                    ),
                )
    for key in ["rx78", "zaku", "ball", "zeong", "oggo"]:
        y = read(OUT / f"replay/fuel-{key}.json")["active"]
        times = [0, 4.5, 9.0, 13.5, 18.0]
        d = np.linalg.norm(np.array(y["q"]) - y["q"][0], axis=1)
        times.append(y["t"][int(np.argmax(d))])
        for i, t in enumerate(times):
            yield (
                f"cycle-{key}-{i}",
                dict(
                    key=key,
                    which="fuel-active",
                    time=t,
                    w=770,
                    h=804,
                    fitTimes=times,
                    ortho=True,
                    fill=0.91,
                    axis=[1.17, -1, 0.36] if key != "ball" else [0.52, -1, 0.34],
                ),
            )


GROUPS["learning"] = learning
