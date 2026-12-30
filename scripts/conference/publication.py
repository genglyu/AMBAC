"""Build and verify the Chinese paper, supplementary material and figure index.

The --check mode reads the saved files only. Building the PDFs requires the
same local CJK fonts, TeX bundle and rendered camera views as the study.
"""

import argparse
import os
import re
import shutil
import struct
import subprocess
import tempfile
from importlib import import_module
from itertools import combinations
from pathlib import Path

from ambac.twin.control.gate import file_digest
from scripts.conference.media import OUT, ROOT, WORK, pack, read

HERE = Path(__file__).resolve().parent
TEX = HERE / "paper"
FIG = WORK / "figures"
LIST = OUT / "publication.json"
BOOKS = {"main": "AMBAC.pdf", "supplement": "supplement.pdf"}
ART = {
    "flight": "rehearsal",
    "learning": "learning_open acquisition experience critical crossed armtransfer",
    "fuel": "wheels profile separation regimes signed",
    "fleet": "overview bodies timeline ellipsoids",
    "physics": "cycle mechanism",
    "solver": "ball_clock coast clearance supply repetition",
    "coverage": "directions",
    "trade": "costs power postures",
    "design": "envelope distribution",
    "actuation": "simultaneous gains coordinated budgets split",
    "observation": "transplant survey intersection delegates objects learner anticipation",
    "revisions": "slip choices routes host deadlines rankers",
    "systems": "spin collision release flightpaths",
    "support": "falling lunar course aiming equipment footfall",
    "supplement": "rulers coupling convergence",
    "margins": "fields twelve wire landing",
}
ISSUES = re.compile(
    r"Missing character:|Overfull |undefined (?:references?|citations?)|"
    r"LaTeX Warning: (?!Text page \d+ contains only floats)|"
    r"Font Warning:|Trying to include PDF file with version|^Warning--|^error:",
    re.MULTILINE,
)


def figures_tex(book):
    # Use the TeX input tree in document order. Style macros contain the
    # argument #1, so match literal figure names only.
    def expand(part, seen):
        if part in seen:
            raise ValueError("Recursive TeX input")
        s = (TEX / (part + ".tex")).read_text()
        return re.sub(r"\\input\{(\w+)\}", lambda m: expand(m[1], seen | {part}), s)

    names = re.findall(
        r"\\(?:figbody|widefig|singlefig|spreadfig)\{([a-z0-9_-]+)\}", expand(book, set())
    )
    if not names or len(set(names)) != len(names):
        raise ValueError("Empty or repeated figure")
    return names


def views():
    from scripts.conference.plates import STAGES

    count = 0
    for key, source in STAGES.items():
        directory = WORK / "plates" / key
        wanted = dict(source())
        manifest = read(directory / "plates.json")
        for name, spec in wanted.items():
            shot = manifest[name]
            with (directory / (name + ".png")).open("rb") as f:
                header = f.read(24)
            if (
                shot["spec"] != spec
                or (shot["bounds"]["clip"] and not spec.get("detail", False))
                or header[:8] != b"\x89PNG\r\n\x1a\n"
                or struct.unpack(">II", header[16:24]) != (spec["w"], spec["h"])
            ):
                raise ValueError("Stale or clipped view " + key + "/" + name)
            count += 1
    return count


def draw():
    print("Camera views", views(), flush=True)
    FIG.mkdir(parents=True, exist_ok=True)
    for module, names in ART.items():
        funs = import_module("scripts.conference.art." + module)
        for name in names.split():
            print("Figure", module, name, flush=True)
            getattr(funs, name)()


def check_labels(report):
    """Use measured ink boxes, including rotated labels, before typesetting."""
    width, height = report["w"], report["h"]
    labels = report["labels"]
    for item in labels:
        x, y, x1, y1 = item["box"]
        if (
            not 0 <= x < x1 <= width
            or not 0 <= y < y1 <= height
            or not item["label"].strip()
            or not item["size"] >= 17
        ):
            raise ValueError(("Clipped or unreadable label", report["name"], item))
    for a, b in combinations(labels, 2):
        x, y, x1, y1 = a["box"]
        u, v, u1, v1 = b["box"]
        if min(x1, u1) - max(x, u) > 0.1 and min(y1, v1) - max(y, v) > 0.1:
            raise ValueError(("Overlapping labels", report["name"], a, b))
    return len(labels)


def sources():
    files = [
        Path(__file__),
        HERE / "plates.py",
        HERE / "panels.py",
        HERE / "camera.py",
        *sorted((HERE / "art").glob("*.py")),
        *sorted(TEX.glob("*.tex")),
        TEX / "works.bib",
    ]
    return {str(p.relative_to(ROOT)): file_digest(p) for p in files}


def attached():
    paths = [
        OUT / name
        for name in (
            "atlas.html",
            "atlas.csv",
            "fuel.csv",
            "fuel_floor.csv",
            "reversal.csv",
            "learning.csv",
            "crossed.csv",
            "screen.csv",
            "budget.csv",
            "survey.csv",
            "selection.csv",
            "supply.csv",
            "power_transfer.csv",
            "turn_split.csv",
            "AMBAC.json",
            "AMBAC-short.json",
        )
    ]
    for group in ("data", "replay"):
        paths.extend(
            sorted(
                p
                for p in (OUT / group).rglob("*")
                if p.is_file() and p.name.endswith((".json", ".json.gz"))
            )
        )
    return {str(p.relative_to(OUT)): file_digest(p) for p in paths}


def article(folder, book):
    names = figures_tex(book)
    log = folder / (book + ".stdout")
    with log.open("w") as f:
        command = ["tectonic", "--print", "--keep-intermediates", "--keep-logs", book + ".tex"]
        proc = subprocess.run(command, cwd=folder, stdout=f, stderr=subprocess.STDOUT, check=False)
    if proc.returncode:
        raise RuntimeError(log.read_text()[-1600:])
    for p in (folder / (book + ".log"), folder / (book + ".blg")):
        if p.is_file():
            problems = [line for line in p.read_text().splitlines() if ISSUES.search(line)]
            if problems:
                raise ValueError((p, problems[:10]))
    if "Trying to include PDF file with version" in log.read_text():
        raise ValueError("Incompatible PDF version")
    aux = (folder / (book + ".aux")).read_text()
    numbered = re.findall(r"\\newlabel\{fig:([^}]+)\}\{\{([^}]+)\}\{(\d+)\}", aux)
    index = {k: dict(label=n, page=int(p)) for k, n, p in numbered}
    if len(numbered) != len(names) or set(index) != set(names):
        raise ValueError("Figure references do not match")
    for key in names:
        report = read(FIG / (key + ".json"))
        if report["name"] != key:
            raise ValueError("Wrong figure metadata")
        index[key].update(labels=check_labels(report), views=report["plates"])
    sections = {
        key: dict(label=num, page=int(page), title=title)
        for key, num, page, title in re.findall(
            r"\\newlabel\{sec:([^}]+)\}\{\{([^}]+)\}\{(\d+)\}\{([^{}]*)\}", aux
        )
    }
    if not sections or len(sections) != aux.count(r"\newlabel{sec:"):
        raise ValueError("Missing section reference")
    path = folder / (book + ".pdf")
    meta = subprocess.check_output(["pdfinfo", path], text=True, env=dict(os.environ, LC_ALL="C"))
    pages = int(re.search(r"^Pages:\s+(\d+)", meta, re.M)[1])
    return dict(
        pages=pages,
        figures=index,
        sections=sections,
        tables=aux.count(r"\newlabel{tab:"),
        equations=aux.count(r"\newlabel{eq:"),
        references=aux.count(r"\bibcite{"),
        sha256=file_digest(path),
        bytes=path.stat().st_size,
    )


def build():
    for book in BOOKS:
        for name in figures_tex(book):
            with (FIG / (name + ".pdf")).open("rb") as f:
                if f.read(8) != b"%PDF-1.5":
                    raise ValueError("Unexpected figure PDF version " + name)
    result = dict(schema="ambac.publication/1", sources=sources(), attachments=attached(), articles={})
    directory = WORK / "proof"
    directory.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=directory) as scratch:
        d = Path(scratch)
        (d / "figures").symlink_to(FIG, target_is_directory=True)
        for f in (*TEX.glob("*.tex"), TEX / "works.bib"):
            shutil.copyfile(f, d / f.name)
        for book, name in BOOKS.items():
            result["articles"][name] = article(d, book)
        if result["sources"] != sources() or result["attachments"] != attached():
            raise ValueError("Changed sources during typesetting")
        for book, name in BOOKS.items():
            for ext in (".aux", ".log", ".stdout", ".bbl", ".blg"):
                proof = d / (book + ext)
                if proof.is_file():
                    proof.replace(directory / proof.name)
            (d / (book + ".pdf")).replace(OUT / name)
        pack(d / LIST.name, result)
        (d / LIST.name).replace(LIST)


def check():
    result = read(LIST)
    if (
        result["schema"] != "ambac.publication/1"
        or result["sources"] != sources()
        or result["attachments"] != attached()
        or set(result["articles"]) != set(BOOKS.values())
    ):
        raise ValueError("Stale study inputs")
    for book, name in BOOKS.items():
        entry = result["articles"][name]
        p = OUT / name
        figures = entry["figures"]
        if (
            file_digest(p) != entry["sha256"]
            or p.stat().st_size != entry["bytes"]
            or set(figures_tex(book)) != set(figures)
            or len(set(r["label"] for r in figures.values())) != len(figures)
            or not all(1 <= r["page"] <= entry["pages"] for r in figures.values())
            or not all(1 <= r["page"] <= entry["pages"] for r in entry["sections"].values())
        ):
            raise ValueError("Invalid publication " + name)
        print(
            name,
            entry["pages"],
            "pages",
            len(figures),
            "figures",
            entry["tables"],
            "tables",
            entry["equations"],
            "numbered equations",
            entry["references"],
            "references",
        )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    g = p.add_mutually_exclusive_group()
    g.add_argument("--check", action="store_true", help="Verify shipped PDFs and their inputs")
    g.add_argument("--figures", action="store_true", help="Render the paper figures without running TeX")
    g.add_argument("--tex-only", action="store_true", help="Reuse freshly rendered figure PDFs")
    args = p.parse_args()
    if not args.check:
        if not args.tex_only:
            draw()
        if args.figures:
            return
        build()
    check()


if __name__ == "__main__":
    main()
