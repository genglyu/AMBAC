"""Offline verification of every RX dash, both grips, the free shield and cost controls."""

import argparse
import json
import shutil
from pathlib import Path

import numpy as np
from ms_armed_check import FOLDER, OUT, ROOT, SHOTS
from playwright.sync_api import sync_playwright

DATA = FOLDER / "rush"
ACTS = ("oblique", "side", "back", "gentle", "drop", "keep")


def read(f):
    return json.loads(f.read_text())


def check(browser, archive=None, private=False, capture=False):
    page = browser.new_page(
        viewport=dict(width=1440, height=1080), device_scale_factor=1.6 if capture else 1
    )
    errors = []
    page.set_default_timeout(30000)
    page.on("request", lambda m: errors.append(m.url) if m.url.startswith(("https:", "http:")) else None)
    page.on("pageerror", lambda m: errors.append(str(m)))
    page.on("console", lambda m: errors.append(m.text[:240]) if m.type == "error" else None)
    loc = page.locator
    url = ROOT / ".local-study/registered/index.html" if private else OUT / "index.html"
    page.goto(url.as_uri() + "#craft=rx78&view=rush&case=oblique&t=4.8&camera=hull")
    page.wait_for_selector("#stage[data-ready=true]")
    if archive:
        page.set_input_files("#folder" if archive.is_dir() else "#zip", str(archive.resolve()))
        page.wait_for_function("""()=>document.querySelector('#status').dataset.error==='true'
           || document.querySelector('#looks [data-value=skin]').getAttribute('aria-pressed')==='true'""")
    if not private:
        assert loc('script[id^="local-"]').count() == 0
    assert loc("#status").get_attribute("data-error") != "true", loc("#status").inner_text()
    assert "六口满推" in loc("#reading").inner_text()
    stage = loc("#stage")
    actual = bool(archive or private)
    checks = []

    def pick(group, name):
        node = loc(f'#{group} [data-value="{name}"]')
        node.click()
        assert node.get_attribute("aria-pressed") == "true", errors

    def sample(t):
        loc("#time").fill(str(round(t, 4)))
        detail = loc("#reading").inner_text()
        assert not errors and all(v not in detail for v in ("NaN", "undefined")), (errors, detail)
        return json.loads(stage.get_attribute("data-rush")), json.loads(
            stage.get_attribute("data-plate")
        )

    def shot(camera, t, name):
        if not capture:
            return
        loc("#framing").select_option(camera)
        sample(t)
        stage.screenshot(path=OUT / "figures" / ("rush_" + name + ".png"), style=SHOTS)

    snapshots = read(DATA / "samples.json")
    assert set(snapshots) == set(ACTS)
    for name in ACTS:
        pick("variants", name)
        root = DATA / name
        row = read(root / "result.json")
        unlock = row["release_s"]
        z = {key: np.asarray(v) for key, v in snapshots[name].items()}
        assert len(z["t"]) == (6 if unlock is None else 9)
        if (root / "flight.npz").is_file():
            with np.load(root / "flight.npz") as raw:
                idx = np.rint(z["t"] / row["dt_s"]).astype(int)
                for key, values in z.items():
                    field = raw[key][idx]
                    np.testing.assert_array_equal(
                        values, field[:, : values.shape[1]] if field.ndim == 2 else field
                    )
        for i, t in enumerate(z["t"]):
            item, plate = sample(t)
            assert item["jets"] == int(np.count_nonzero(z["u"][i, :6] > 1.0)), (item, name, t)
            assert item["lit"] == z["lit"][i]
            assert plate["free"] != z["latched"][i]
            if not plate["free"]:
                assert max(plate["error"], plate["turn"]) < 1.0e-5
            np.testing.assert_allclose(item["world"], z["qpos"][i, :3], atol=1.0e-6)
            np.testing.assert_allclose(plate["world"], z["shield"][i, :3], atol=1.0e-6)
            np.testing.assert_allclose(
                [item["t"], item["distance"], item["speed"]],
                [t, z["along"][i], z["speed"][i]],
                atol=1.0e-5,
            )
            record = dict(name=name, t=t)
            if actual:
                loc("#verify").click()
                data = loc("#fit").evaluate("n=>({...n.dataset})")
                assert data["ok"] == "true", (name, t, loc("#fit").inner_text())
                for k in ("plateCount", "hiltCount", "gearCount"):
                    assert int(data[k]) > 0, (name, k, data)
                for k in (
                    "residual",
                    "socketError",
                    "gripError",
                    "leftGrip",
                    "hiltPeak",
                    "gearPeak",
                    "platePeak",
                ):
                    record[k] = float(data[k])
                    assert record[k] < 1.0e-5, record
            checks.append(record)
        shot("both", row["ignition_s"], name)
        if name == "oblique":
            for camera, t, key in (
                ("hull", 0, "start"),
                ("hull", 0.56, "release"),
                ("both", 1.6, "slew"),
                ("hull", 4.8, "burn"),
                ("nose", 4.8, "nose"),
                ("tail", 5.8, "tail"),
                ("plate", 6.4, "plate"),
                ("both", row["total_s"], "end"),
            ):
                shot(camera, t, key)
            loc("#framing").select_option("hull")
            for style in ("overlay", "mechanics") if actual else ("mechanics",):
                pick("looks", style)
                shot("hull", 4.8, style)
            if actual:
                pick("looks", "skin")
        if name == "drop":
            shot("both", unlock, "lift")
        if name == "keep":
            shot("nose", 4.8, "retained")
        loc("#framing").select_option("hull")
    loc("#dash-compare summary").click()
    ranks = read(DATA / "crossings.json")
    for width, distance in ((320, 30), (390, 60), (768, 100), (1080, 60)):
        page.set_viewport_size(dict(width=width, height=960))
        loc("#dash-distance").select_option(str(distance))
        assert page.evaluate("document.documentElement.scrollWidth<=innerWidth+1"), width
        ordered = [r["name"] for r in ranks if r["distance_m"] == distance]
        assert loc("#dash-scores button").evaluate_all("a=>a.map(n=>n.dataset.name)") == ordered
    page.set_viewport_size(dict(width=1440, height=1080))
    for k in "tmw":
        loc("#dash-" + k).fill("0")
    assert loc("#dash-scores button").count() == 0
    loc("#dash-w").fill("1")
    assert loc("#dash-recommend").get_attribute("data-ref") == "keep"
    loc("#dash-must-throw").check()
    assert loc("#dash-recommend").get_attribute("data-ref") == "gentle"
    loc("#dash-equal").click()
    loc("#dash-must-throw").uncheck()
    loc("#dash-scores button[data-name=oblique]").click()
    state = json.loads(stage.get_attribute("data-rush"))
    assert abs(state["distance"] - 60.0) < 0.04
    assert not errors, errors
    pick("scenes", "armed")
    assert stage.get_attribute("data-rush") is None and loc("#dash-compare").is_hidden()
    pick("vehicles", "zaku")
    assert not loc('#scenes [data-value="rush"]').count()
    assert not errors, errors
    if actual:
        label = "private" if private else "folder" if archive.is_dir() else "zip"
        (DATA / ("skin_" + label + ".json")).write_text(json.dumps(checks, indent=2) + "\n")
    print(
        "Checked",
        len(checks),
        "samples, six trajectories, two grips, six booster valves and three crossings offline.",
    )
    page.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--archive", type=Path)
    options.add_argument("--private", action="store_true")
    parser.add_argument("--capture", action="store_true")
    opt = parser.parse_args()
    if opt.capture and not (opt.archive or opt.private):
        parser.error("Capture requires the supplied files")
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--enable-unsafe-swiftshader", "--disable-dev-shm-usage"],
        )
        check(browser, **vars(opt))
        browser.close()
