"""AMBAC 五机试飞场和仿真。"""

import argparse
import sys


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("command", choices=("serve", "check", "solve"), help="试飞场、构型检查或状态求解")
    cmd = cli.parse_args(sys.argv[1:2]).command
    if cmd == "serve":
        from viewer.orbit.serve import main as serve

        return serve(sys.argv[2:])
    if cmd == "check":
        from viewer.orbit.serve import main as serve

        return serve(["--check", *sys.argv[2:]])
    from .twin.controller import main as solve

    del sys.argv[1]
    solve()


if __name__ == "__main__":
    main()
