"""Open the offline file at desktop and phone widths. Exercise all 130 selections and CSV export."""

import csv
import io
import os

import numpy as np
from playwright.sync_api import sync_playwright

from scripts.conference.atlas_data import HZ, MODES, ORDER, OUT, collect, durations


def inspect(page, atlas):
    m = durations(atlas)
    page.goto((OUT / "atlas.html").as_uri())
    page.evaluate("document.fonts.ready")
    l = page.locator
    if page.evaluate(
        "document.body.scrollWidth > innerWidth || Array.from(document.images).some(x=>!x.naturalWidth)"
    ):
        raise ValueError("Check overflow or missing pictures")
    for i, mode in enumerate([*MODES, "best"]):
        l(f'[data-mode="{mode}"]').click()
        t = m.min(-1) if mode == "best" else m[:, :, i]
        for tick in [1, HZ, 100, 101, 144, 145, 450, 100]:
            l("#due").evaluate("(e,n)=>{e.value=n;e.dispatchEvent(new Event('input'))}", tick)
            want = (t <= tick).sum(1)
            counts = np.array([int(v.split()[0]) for v in l(".count").all_text_contents()])
            assert int(l("#total").text_content()) == want.sum()
            assert np.array_equal(want, counts)
            assert l(".cells .none").count() == np.isinf(t).sum()
            assert l(".cells .late").count() == ((t > tick) & np.isfinite(t)).sum()
    l('[data-tick="25"]').click()
    assert int(l("#total").text_content()) == 52
    l('[data-tick="100"]').click()
    l("#explain").click()
    assert l("#notes").is_visible()
    page.keyboard.press("Escape")
    assert not l("#notes").is_visible()
    start = page.locator(".active .cells button[aria-pressed=true]")
    start.press("ArrowDown")
    assert l("#axis").input_value() == "17"
    l("#opposite").click()
    assert l("#axis").input_value() == "8"
    print("checked deadlines at", page.viewport_size["width"], flush=True)


def selection(page, atlas):
    for j, k in enumerate(ORDER):
        page.locator(".rig").nth(j).click()
        for i, row in enumerate(atlas["vehicles"][k]):
            page.select_option("#axis", value=str(i))
            short = min(q["ticks"] for mode in MODES if (q := row[mode]["quick"]))
            assert page.locator("#quicktime").text_content() == f"{short / HZ:.2f} s"
            assert page.locator("#portrait").get_attribute("data-rig") == k
            for clock in ("fixed", "quick"):
                values = page.evaluate(
                    """view=>{
                    document.querySelector('[data-view='+view+']').click()
                    return Array.from(document.querySelectorAll('#trials tr')).map(
                        row=>Array.from(row.querySelectorAll('td')).map(td=>td.innerText))
                }""",
                    clock,
                )
                for v, key in zip(values, MODES, strict=True):
                    r = row[key][clock]
                    if r is None:
                        assert len(v) == 1 and not v[0].isascii()
                    else:
                        assert len(v) == 4 and v[0] == f"{r['ticks'] / HZ:.2f}"
                        for actual, expected, eps in zip(
                            v[1:],
                            [r["kg"], r["work_kJ"], r["load"] * 100],
                            [0.001, 0.01, 0.05],
                            strict=True,
                        ):
                            if actual.startswith("<"):
                                assert expected < float(actual[1:])
                            else:
                                assert abs(float(actual.replace(",", "")) - expected) <= eps + 1e-8
    print("checked 130 tasks, both clocks", flush=True)


def compare_csv(page):
    with page.expect_download() as pending:
        page.locator("#download").click()
    location = pending.value.path()

    def rows(path):
        return list(csv.DictReader(io.StringIO(path.read_text(encoding="utf-8-sig"))))

    a, b = rows(location), rows(OUT / "atlas.csv")
    assert len(a) == 780
    for left, right in zip(a, b, strict=True):
        for key, v in left.items():
            if v != right[key]:
                assert float(v) == float(right[key])
    print("checked 780 CSV records", flush=True)


def main():
    errors = []
    atlas = collect()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(channel=os.environ.get("AMBAC_CHROME", "chrome"))
        for width in (320, 768, 1440):
            page = browser.new_page(viewport=dict(width=width, height=940))
            page.set_default_timeout(7000)
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("request", lambda r: errors.append(r.url) if r.url.startswith("http") else None)
            inspect(page, atlas)
            if width == 1440:
                selection(page, atlas)
                compare_csv(page)
            page.close()
        browser.close()
    if errors:
        raise ValueError(errors)


if __name__ == "__main__":
    main()
