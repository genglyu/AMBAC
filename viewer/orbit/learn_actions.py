"""Practice in the flight simulator. Publish only re-executed Weftlark common actions."""

import argparse
import hashlib
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from math import dist
from pathlib import Path

from ambac.twin.control.adaptive.common import rank, reader

from .check_paths import batch
from .qualify import FLEET, HERE, sha

CONDITIONS = ["rest_auto", "cruise_rated"]


def select(group, checks, conditions=CONDITIONS):
    """Keep a projected acceleration distinct from successful tracking."""
    if not group:
        return None, {}
    if len(conditions) != 2 or any(len(entry["rows"]) != 2 for entry in group.values()):
        raise ValueError("Acceleration review requires two independent executions per candidate")
    method = dict(
        choices=sorted(group, reverse=True),
        conditions=[dict(name=name) for name in conditions],
    )
    reviews = {}
    for task in ("requested", "projected"):
        rows = []
        for i, condition in enumerate(conditions):
            for candidate in method["choices"]:
                r = group[candidate]["rows"][i]
                success = r["safe"] and r["outcome"] == "success" and 0 <= r["drift"] <= 0.2
                if task == "projected":
                    # Only record an achievable direction if both executions
                    # agree on it. This never counts as satisfying the request.
                    other = group[candidate]["rows"][1 - i]
                    u, v = r["vector"], other["vector"]
                    nu, nv = dist(u, (0, 0, 0)), dist(v, (0, 0, 0))
                    success = (
                        r["outcome"] in ("success", "failure")
                        and r["safe"]
                        and 0 <= r["drift"] <= 2
                        and nu > 0
                        and nv > 0
                        and dist([x / nu for x in u], [x / nv for x in v]) < 1e-6
                    )
                if r["mesh"] and checks[r["mesh"]]["collisions"]:
                    success = False
                grade = "success" if success else "failure"
                rows.append(
                    dict(
                        condition=condition,
                        candidate=candidate,
                        outcome="unknown" if r["outcome"] == "unknown" else grade,
                        cost=r["cost"] if task == "requested" else r["drift"],
                    )
                )
        reviews[task] = review = rank(method, rows)
        if chosen := review["selected"]:
            data = group[chosen]
            evidence = [
                {
                    k: r[k]
                    for k in ("onset", "t90", "axial", "gain6", "gain", "drift", "vector")
                    if k in r
                }
                for r in data["rows"]
            ]
            return dict(**data["action"], task=task, measured=evidence), reviews
    return None, reviews


def train(model, out, jobs):
    out.mkdir(parents=True, exist_ok=False)

    def worker(pair):
        k, shard = pair
        subprocess.run(
            ["node", Path(__file__).with_suffix(".mjs"), model, k, out, str(shard), "3"], check=True
        )

    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(worker, product(FLEET, range(3))))
    checks = {}
    for key in ("rx78", "zaku"):
        checks.update(batch((sorted(out.glob(key + "-*.json")), key)))
    (out / "geometry.json").write_text(json.dumps(checks, sort_keys=True))
    publish(out, checks)
    transitions(model, out, jobs)


def transitions(model, out, jobs):
    directory = out / "transitions"
    directory.mkdir()
    starts = out / "actions.json"
    (directory / "actions.json").write_bytes(starts.read_bytes())

    def worker(pair):
        k, side = pair
        subprocess.run(["node", HERE / "learn_links.mjs", model, k, directory, side], check=True)

    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(worker, product(FLEET, "AD")))
    checks = {}
    for key in ("rx78", "zaku"):
        checks.update(batch((sorted(directory.glob(key + "-*.json")), key)))
    (directory / "geometry.json").write_text(json.dumps(checks, sort_keys=True))
    book = json.loads(starts.read_bytes())
    evidence = {}
    for k in FLEET:
        links = book["vehicles"][k]["links"] = {}
        for side in "AD":
            for stage in json.loads((directory / f"{k}.{side}.json").read_bytes()):
                label = stage["id"]
                action, review = select({label: stage}, checks, ["9s_0.3s", "11s_0.5s"])
                evidence[label] = review
                if action:
                    links.setdefault(stage["code"], []).append(dict(id=label, **action))
        print(k, sum(map(len, links.values())), "transitions", flush=True)
    trace = json.dumps(evidence, sort_keys=True, separators=(",", ":")).encode()
    (directory / "reviews.json").write_bytes(trace)
    book["transition_reviews"] = hashlib.sha256(trace).hexdigest()
    starts.write_text(json.dumps(book, separators=(",", ":"), allow_nan=False) + "\n")


def publish(out, checks):
    vehicles = {}
    evidence = {}
    for k in FLEET:
        actions = {}
        evidence[k] = {}
        for i in range(3):
            d = json.loads((out / f"{k}.{i}.json").read_text())
            record = vehicles.setdefault(k, dict(model=d["model"], mass=d["mass"], actions=actions))
            assert d["model"] == record["model"] and record["mass"] == d["mass"]
            for key, group in sorted(d["proposals"].items()):
                result, reviews = select(group, checks)
                evidence[k][key] = reviews
                if result:
                    actions[key] = result
        assert len(evidence[k]) == 52
        print(k, len(actions), sum(v["task"] == "requested" for v in actions.values()), flush=True)
    trace = json.dumps(evidence, sort_keys=True, separators=(",", ":")).encode()
    (out / "reviews.json").write_bytes(trace)
    book = dict(
        schema="ambac.actions.1",
        recipes=sha(HERE / "recipes.json"),
        fleet=sha(HERE.parents[1] / "models/fleet.json"),
        reader=sha(reader("self_model")),
        reviews=hashlib.sha256(trace).hexdigest(),
        vehicles=vehicles,
    )
    (out / "actions.json").write_text(
        json.dumps(book, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n"
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("model", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=5)
    args = cli.parse_args()
    train(args.model, args.out, args.jobs)
