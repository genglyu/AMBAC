"""Rebuild the numerical substudies in dependency order, without any graphics assets."""

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/twin"
GROUPS = {
    "payload": ("payload", "maneuvers"),
    "atlas": (
        "envelope_search",
        "mobility",
        "performance",
        "morph_study",
        "mount_study",
        "profile_study",
        "profile_exit",
        "profile_attitude",
        "circles",
    ),
    "pods": ("angular", "morph_turn", "morph_loop", "large_turn", "drums", "hybrid", "morph_exit"),
    "retreat": ("retreat_study", "depletion_study", "layout_exit"),
    "surface": ("surface_study",),
}
SERIAL = {"payload", "performance", "angular"}


def plan(groups, workers, refresh):
    if workers < 1:
        raise ValueError("Specify at least one worker")
    wanted = set(groups)
    if not wanted <= GROUPS.keys():
        raise ValueError("Unknown study group")
    if refresh or not all((OUT / k / (k + ".xml")).exists() for k in ("rx78", "zaku")):
        yield ["build", "--physics-only"]
    if "atlas" in wanted:
        # The small physics package omits raw trajectory histories.
        if (
            not (OUT / "payload/maneuvers/summary.json").is_file()
            or not (OUT / "payload/balanced.npz").is_file()
        ):
            wanted.add("payload")
        if refresh or not (OUT / "authority.json").exists():
            yield ["authority", "--workers", str(workers)]
        if refresh or not (OUT / "flights/rx78_vector_fast.npz").exists():
            yield ["study", "--workers", str(workers)]
    for group, modules in GROUPS.items():
        if group in wanted:
            for module in modules:
                yield [module] if module in SERIAL else [module, "--workers", str(workers)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--only",
        choices=tuple(GROUPS),
        nargs="+",
        default=list(GROUPS),
        help="One or more groups. By default recompute all groups.",
    )
    parser.add_argument("--workers", type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument(
        "--base",
        action="store_true",
        help="Also regenerate the two base plants and, with atlas, the baseline flights.",
    )
    parser.add_argument(
        "--list", action="store_true", help="Print the selected commands without writing"
    )
    args = parser.parse_args()
    env = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}
    for module, *flags in plan(args.only, args.workers, args.base):
        cmd = [sys.executable, "-u", "-m", "ambac.twin." + module, *flags]
        print(shlex.join(cmd), flush=True)
        if not args.list:
            subprocess.run(cmd, cwd=ROOT, env=env, check=True)


if __name__ == "__main__":
    main()
