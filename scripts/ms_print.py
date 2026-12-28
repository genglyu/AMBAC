"""Print checked A4 pages from the saved numerical evidence."""

import shutil
from pathlib import Path

from ms_report import blocks
from playwright.sync_api import sync_playwright


def print_supplement(pageset, dest, *, cover, heading, extra_css):
    css = (
        Path(__file__).with_name("ms_report.css").read_text().split(":is(#p2")[0]
        + Path(__file__).with_name(extra_css).read_text()
    )
    n = len(pageset)
    body = blocks(pageset).replace("AMBAC  /  MS • 05", heading)
    target = dest / "report.html"
    target.write_text(f"""<!doctype html><html lang="zh-CN"><head>
    <meta charset="utf-8"><meta name="viewport" content="width=820">
    <title>{cover}</title>
    <style>{css}</style></head><body>{body}</body></html>""")
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--disable-dev-shm-usage"],
        )
        doc = browser.new_page(viewport={"width": 860, "height": 1150}, offline=True)
        doc.emulate_media(media="print")
        doc.goto(target.as_uri())
        doc.evaluate("document.fonts.ready")
        pages = doc.evaluate("""()=>{
            if(![...document.images].every(x=>x.complete&&x.naturalWidth))throw Error("missing capture")
            return [...document.querySelectorAll("section")].map(s=>{
              const [h,m,f]=s.children,box=x=>x.getBoundingClientRect()
              const spare=box(s).bottom-box(m).bottom-box(f).height-11*96/25.4
              const wide=[...s.querySelectorAll("table,svg,h1,img,td,th,footer,main,p,figure")].filter(
                  item=>box(item).width>box(m).width+1 || item.scrollWidth>item.clientWidth+2
                  || box(item).right>box(m).right+2 || box(item).left<box(m).left-2)
              return [s.id,Math.floor(spare),wide.map(x=>x.tagName+' '+x.textContent.slice(0,16))]
            })
        }""")
        print("Unoccupied vertical pixels", [(i, k) for i, k, _ in pages])
        over = [(i, k, q) for i, k, q in pages if q or k < 4]
        if over:
            print("Check:", over)
        if len(pages) != n or over:
            raise ValueError("Review typesetting")
        doc.pdf(
            path=dest / "report.pdf",
            print_background=True,
            prefer_css_page_size=True,
            tagged=True,
            outline=True,
        )
        browser.close()
    print("Printed", n, "pages")
