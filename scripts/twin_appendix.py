"""Append the same seven data-driven pages to earlier, differently sized reports.

Keep the historical experiments and page numbers intact. Separate shadow
roots isolate the A4 typography from both old stylesheets. The links on the
first page target the host IDs and work in both HTML and Chromium's PDF.
"""

import re
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
BEGIN = "<!--AMBAC-FORMS-->"
END = "<!--/AMBAC-FORMS-->"


def attach(html, supplement=None):
    html = re.sub(re.escape(BEGIN) + ".*?" + re.escape(END), "", html, flags=re.S)
    if supplement is None:
        record = ROOT / "results/twin/forms.html"
        if not record.is_file():
            return html
        supplement = record.read_text(encoding="utf-8")
    raw = supplement.partition("<style>")[2].partition("</style>")[0]
    styles = raw.replace(":root {", ":host {").replace("body {", ":host {")
    styles += (
        ":host{display:block} article{height:296.85mm;margin:0} article:last-child{break-after:auto}"
    )
    chapters = re.findall(r'<article id="([^"]+)".*?</article>', supplement, flags=re.S)
    if chapters != ["ball", "zeong", "oggo", "balance", "departure", "drums", "mounts"]:
        raise ValueError("Unexpected supplement sections")
    short_pages = re.findall("<article .*?</article>", supplement, flags=re.S)
    append = [
        """<style>
      @page pods {size:A4;margin:0}
      .forms-sheet {page:pods;display:block;break-before:page;margin:0 auto;width:210mm}
      @media screen {.forms-sheet {margin:18px auto}}
      </style>"""
    ]
    for key, body in zip(chapters, short_pages, strict=True):
        body = body.replace(
            "<small>空间与低重力机动</small>", "<small>补篇　/　无腿机体的姿态控制</small>"
        )
        body = body.replace("自由基座多刚体仿真　/　MuJoCo", "补篇　/　独立的六轴力学模型　/　MuJoCo")
        append.append(
            f'<div id="forms-{key}" class="forms-sheet"><template shadowrootmode="open"><style>{styles}</style>{body}</template></div>'
        )
    index = (
        BEGIN
        + """<span style="margin-left:auto;color:#087889;font-size:0.95em;letter-spacing:0">补篇　<a href="#forms-ball">铁球</a>　<a href="#forms-zeong">吉翁号</a>　<a href="#forms-oggo">食人魔</a></span>"""
        + END
    )
    return html.replace("</header>", index + "</header>", 1).replace(
        "</body>", BEGIN + "".join(append) + END + "</body>"
    )


def update(browser, root, short):
    for folder, pdf in (
        (root / "results", "AMBAC-report.pdf"),
        (root / "results/origin", "AMBAC-flight.pdf"),
    ):
        path = folder / "report.html"
        if not path.is_file():
            continue
        html = attach(path.read_text(encoding="utf-8"), short)
        if attach(html, short) != html:
            raise ArithmeticError("Duplicate supplement")
        with TemporaryDirectory(dir=folder, prefix=".print-") as tmp:
            dest = Path(tmp) / path.name
            dest.write_text(html, encoding="utf-8")
            p = browser.new_page(viewport=dict(width=1350, height=1120))
            p.emulate_media(media="print")
            p.goto(dest.as_uri())
            p.evaluate("document.fonts.ready.then(()=>0)")
            sizes = p.evaluate("""()=>Array.from(document.querySelectorAll(".forms-sheet"),a=>{
                const s=a.shadowRoot,b=s.querySelector('.body'),foot=s.querySelector('footer');
                return [Math.floor(foot.getBoundingClientRect().top-b.getBoundingClientRect().bottom),
                        b.scrollWidth-b.clientWidth];
            })""")
            print(pdf, "appendix", sizes, flush=True)
            if len(sizes) != 7 or any(a < 8 or b > 1 for a, b in sizes):
                raise ArithmeticError("Invalid appendix layout")
            p.pdf(
                path=str(Path(tmp) / pdf),
                print_background=True,
                prefer_css_page_size=True,
                tagged=True,
                outline=True,
            )
            p.close()
            dest.replace(path)
            (Path(tmp) / pdf).replace(folder / pdf)
