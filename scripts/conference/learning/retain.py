"""Admit independently reconstructed practice pairs. Only sensor channels feed the estimator."""

import argparse
from pathlib import Path

from ambac.twin.control.adaptive.features import describe
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.learning.bank import Bank, check_pair
from scripts.conference.learning.runner import folder_at, inputs, read, save
from scripts.conference.learning.tasks import design
from scripts.conference.rollouts import guide
from scripts.study.adaptive_teacher import readout


def retain(root, scope, *, limit=None):
    bank = Bank(scope)
    for key, case in design().items():
        suite, group, i = key
        if suite != "drill" or scope != group or (limit and i >= limit):
            continue
        folders = [folder_at(root, case, s, "practice") for s in (5000, 2500)]
        grades = [read(f / "proof.json") for f in folders]
        if any(g["trial"] != digest(case) or g["inputs"] != digest(inputs()) for g in grades):
            raise ValueError("Changed experiment")
        if not check_pair(grades):
            bank = bank.advance(grades)
            continue
        for folder, grade in zip(folders, grades, strict=True):
            if file_digest(folder / "weftlark.jsonl.gz") != grade["evidence"]:
                raise ValueError("Altered execution evidence")
        high = folders[-1]
        r = read(high / "adaptation.json")
        obs = read(high / "observations.json")
        if digest(obs) != grades[1]["survey_sha"] or r["request"] != case["request"]:
            raise ValueError("Different sensory observations or request")
        if scope == "local":
            b, x, t, f = readout(case["request"], obs)
            bank = bank.advance(grades, r, features=describe(b, x, t, f))
        else:
            bank = bank.advance(grades, r, book=guide("shared"))
    state = bank.export()
    assert Bank.read(state).export() == state
    return state


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("scope", choices=("local", "large"))
    p.add_argument("--limit", type=int)
    args = p.parse_args()
    state = retain(args.root, args.scope, limit=args.limit)
    tag = "pilot" if args.limit else "memory"
    save(args.root / f"{tag}-{args.scope}.json", state)
    print(args.scope, len(state["entries"]), len(state["history"]), state["identity"])
