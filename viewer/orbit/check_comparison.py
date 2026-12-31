"""Open the offline comparison, inspect every axis and check exported rows."""

import argparse
import csv
from math import isclose
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera

from .qualify import PREFERENCES


def check(browser, source, out, width, height):
    errors = []
    p = browser.new_page(viewport=dict(width=width, height=height), accept_downloads=True)
    p.on("pageerror", lambda e: errors.append(str(e)))
    p.on("request", lambda req: errors.append(req.url) if req.url.startswith("http") else None)
    p.goto(source.resolve().as_uri())
    name = "wide" if width > 600 else "small"

    def snapshot(label):
        assert not errors, errors
        assert p.evaluate("document.body.scrollWidth<=innerWidth")
        p.screenshot(path=out / (name + "-" + label + ".png"), full_page=True)

    def download(count, *, timed=False):
        with p.expect_download() as event:
            p.click("#save")
        file = out / event.value.suggested_filename
        event.value.save_as(file)
        with file.open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == count
        assert all(float(r["settled_s"]) > 0 for r in rows if r.get("settled_s"))
        assert len(set(r["vehicle"] for r in rows)) == 5
        if timed:
            assert len(rows) == 1040
            choices = {"mixed-normal": [50, 20, 15, 15], **PREFERENCES}
            assert {r["policy"] for r in rows} == set(choices)
            for r in rows:
                sent = [
                    float(r["trial_weight_" + n]) * 100
                    for n in ("time", "attitude", "work", "propellant")
                ]
                assert sent == choices[r["policy"]]
            for r in rows:
                assert r["group"] == "weights" and float(r["weight_time"]) == 1
                assert (
                    float(r["weight_work"])
                    == float(r["weight_attitude"])
                    == float(r["weight_propellant"])
                    == 0
                )
                assert isclose(float(r["review_loss"]), float(r["settled_s"]) / 3)
            assert any(r["loss"] != r["review_loss"] for r in rows)
        if "final_angle_deg" in rows[0]:
            for row in rows:
                angle = dict(middle=60, novel=75, long=90).get(row["group"], 30)
                assert float(row["angle_deg"]) == angle
                assert float(row["window_s"]) == (60 if angle > 30 else 18)
                if row["settled_s"]:
                    assert float(row["final_angle_deg"]) <= 0.5
                    assert 0 < float(row["angular_entry_s"]) <= float(row["settled_s"])
                    assert float(row["tail_peak_m_s"]) <= 0.05 + 1e-10
                    assert isclose(
                        float(row["braking_delay_s"]),
                        float(row["settled_s"]) - float(row["angular_entry_s"]),
                        abs_tol=1e-10,
                    )

    def matrix(count, rows):
        n = p.locator("#matrix .cell").count()
        assert n == count and p.locator("#one tbody tr").count() == rows
        totals = p.locator("#solvers tbody tr").evaluate_all(
            "(rows) => rows.map(r => Array.from(r.cells).slice(1).reduce((n,v)=>n+Number(v.textContent),0))"
        )
        assert totals == [count] * rows
        assert p.evaluate("""()=> {
          const buttons=[...document.querySelectorAll('#matrix button.cell')]
          for(const b of buttons){
            b.click()
            for (const row of document.querySelectorAll('#one tbody tr'))
              if (!row.cells[1].textContent.trim()) return false
            if(b.getAttribute('aria-pressed')!=='true'||document.getElementById('axis').value!==b.dataset.i)return false
          }
          return true
        }""")
        assert not errors
        download(count * rows)

    try:
        p.wait_for_selector("#one tbody tr", timeout=10000)
        assert "vehicle=zaku&axis=1,0,0" in p.get_attribute("#simulate", "href")
        snapshot("grid")
        assert p.locator("#matrix .overlap").count() == 19
        p.click("#solverBreakdown summary")
        assert p.locator("#solvers tbody tr").first.locator("td").all_text_contents()[1:] == [
            "49",
            "63",
            "2",
            "16",
            "0",
            "0",
            "0",
        ]
        snapshot("solver")
        before = p.get_attribute("#simulate", "href")
        p.click("#nextJoint")
        assert p.locator('#matrix .overlap[aria-pressed="true"]').count() == 1
        assert p.get_attribute("#simulate", "href") != before
        p.select_option("#metric", "overlap_s")
        assert "重叠" in p.inner_text("#finding")
        p.select_option("#metric", "settled_s")
        matrix(130, 6)
        p.select_option("#compare", "mixed-normal,fixed-normal")
        assert p.locator("#matrix .fail").count() == 102
        assert p.locator("#matrix .overlap").count() == 44
        p.select_option("#metric", "propellant_kg")
        assert "4 项同时摆肢和喷射，24 项全程关阀" in p.inner_text("#observed")
        assert "左侧更低 1 项，相同 0 项，更高 3 项" in p.inner_text("#observed")
        snapshot("observed")
        p.select_option("#sample", "held")
        assert p.locator("#solvers tbody tr").first.locator("td").all_text_contents()[1:] == [
            "0",
            "0",
            "79",
            "33",
            "8",
            "0",
            "0",
        ]
        p.click("#solverBreakdown summary")
        assert p.is_visible("#simulate")
        assert "axis=" in p.get_attribute("#simulate", "href")
        snapshot("held")
        matrix(120, 6)
        p.select_option("#sample", "practice")
        matrix(120, 6)
        for group, angle, n in [("middle", 60, 130), ("novel", 75, 120)]:
            p.select_option("#sample", group)
            assert f"&angle={angle}&window=60" in p.get_attribute("#simulate", "href")
            p.select_option("#compare", "mixed-fast,prior-fast")
            matrix(n, 8)
        p.select_option("#sample", "long")
        assert "&angle=90&window=60" in p.get_attribute("#simulate", "href")
        snapshot("long")
        matrix(130, 8)
        p.click('[data-view="weights"]')
        p.click("#fastest")
        assert p.input_value("#metric") == "loss"
        assert "100%" in p.inner_text("#terms")
        download(1040, timed=True)
        p.locator("#share0").press("Home")
        assert p.input_value("#share0") == "1"
        assert "没有预先试飞" not in p.inner_text("#resolved")  # still 100% time
        for preset in ("rapid", "equal", "thrift"):
            p.click("#" + preset)
            assert p.get_attribute("#" + preset, "aria-pressed") == "true"
            assert p.input_value("#compare") == preset + ",mixed-normal"
            assert "重新求解的 130 项" in p.inner_text("#resolved")
            assert "&weights=" + ",".join(map(str, PREFERENCES[preset])) + "&" in p.get_attribute(
                "#simulate", "href"
            )
        assert "推进剂 60%" in p.inner_text("#terms")
        assert "&weights=15,10,15,60&limits=0.5,0.05" in p.get_attribute("#simulate", "href")
        assert "最低损失" in p.inner_text("#change")
        snapshot("reprice")
        p.locator("#share2").press("ArrowRight")
        assert "没有预先试飞" in p.inner_text("#resolved")
        assert p.get_attribute("#thrift", "aria-pressed") == "false"
        p.click("#restore")
        assert "停稳时间 50%" in p.inner_text("#terms")
        p.select_option("#compare", "work,mixed-normal")
        p.select_option("#metric", "work_kJ")
        snapshot("weights")
        matrix(130, 8)
        p.click('[data-view="move"]')
        p.select_option("#moveCraft", "ball")
        assert p.locator("#axesMove tbody tr").count() == 12
        assert p.locator("#reverse tbody tr").count() == 10
        for value in ("0.05", "0.5", "2", "0.2"):
            p.select_option("#cone", value)
        assert "超限" in p.inner_text("#axesMove")
        snapshot("motion")
        download(70)
        p.click('[data-view="turn"]')
        assert p.input_value("#craft") == "ball"
        p.goto(
            source.resolve().as_uri()
            + "#group=novel&compare=mixed-normal,prior-normal&vehicle=oggo&axis=4&metric=settled_s"
        )
        p.wait_for_function("document.querySelector('#compare').value==='mixed-normal,prior-normal'")
        assert p.input_value("#sample") == "novel"
        assert p.input_value("#craft") == "oggo" and p.input_value("#axis") == "4"
        assert "&angle=75&window=60" in p.get_attribute("#simulate", "href")
        p.goto(source.resolve().as_uri() + "#view=weights&vehicle=ball&axis=10&weights=0,0,0,1")
        p.wait_for_function("document.querySelector('#terms').textContent.includes('推进剂 100%')")
        assert "&weights=0,0,0,1" in p.get_attribute("#simulate", "href")
        p.goto(
            source.resolve().as_uri()
            + "#view=weights&vehicle=ball&axis=21&compare=work,mixed-normal&metric=braking_delay_s&weights=0,0,100,0"
        )
        p.wait_for_function("document.querySelector('#why').textContent.includes('秒末速达标')")
        assert p.input_value("#metric") == "braking_delay_s"
        snapshot("braking")
        p.goto(source.resolve().as_uri() + "#group=held&solver=1")
        p.wait_for_selector("#solverBreakdown[open] #solvers")
        assert p.locator("#solvers").evaluate("t => t.scrollWidth <= t.parentElement.clientWidth")
        assert p.locator("#solverBreakdown").evaluate("s => s.getBoundingClientRect().top < 48")
        assert not errors, errors
        print(name, "matched", 4 * 130 + 3 * 120, "requests, nine downloads, no external requests")
    finally:
        p.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        browser = camera(pw)
        try:
            for size in [(1440, 960), (390, 845)]:
                check(browser, args.input, args.output, *size)
        finally:
            browser.close()


if __name__ == "__main__":
    main()
