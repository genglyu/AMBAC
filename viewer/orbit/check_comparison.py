"""Open the offline comparison, inspect every axis and check exported rows."""

import argparse
import csv
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.render import camera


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

    def download(count):
        with p.expect_download() as event:
            p.click("#save")
        file = out / event.value.suggested_filename
        event.value.save_as(file)
        with file.open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == count
        assert all(float(r["settled_s"]) > 0 for r in rows if r.get("settled_s"))
        assert len(set(r["vehicle"] for r in rows)) == 5

    def matrix(count, rows):
        n = p.locator("#matrix .cell").count()
        assert n == count and p.locator("#one tbody tr").count() == rows
        assert p.evaluate("""()=> {
          const buttons=[...document.querySelectorAll('#matrix button.cell')]
          for(const b of buttons){
            b.click()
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
        matrix(130, 6)
        p.select_option("#compare", "mixed-normal,fixed-normal")
        assert p.locator("#matrix .fail").count() == 102
        p.select_option("#metric", "propellant_kg")
        p.select_option("#sample", "held")
        assert p.is_hidden("#simulate")
        snapshot("held")
        matrix(120, 6)
        p.click('[data-view="weights"]')
        p.select_option("#compare", "work,mixed-normal")
        p.select_option("#metric", "work_kJ")
        snapshot("weights")
        matrix(130, 5)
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
        assert not errors
        print(name, "matched", 130 + 120 + 130, "requests, four CSV exports, no external requests")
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
