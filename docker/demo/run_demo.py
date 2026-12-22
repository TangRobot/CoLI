"""Headless CoLI demo: CAD, workspace, direct mapping and LeRobot recording."""
import os
import pathlib
import sys
import tempfile

import geometry
import teleop


def main():
    """Run all checks and print the result line."""
    repo = pathlib.Path(__file__).resolve().parents[2]
    out = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="coli_")
    out = tempfile.mkdtemp(prefix="run_", dir=out)
    print(f"[demo] outputs in {out}", flush=True)
    results = {}
    results["A cad"], disk, gap = geometry.check_cad(repo)
    results["B workspace"] = geometry.check_workspace(disk, gap)
    results["C direct mapping"] = teleop.run_direct(repo, out, negative=False)
    results["D lerobot"] = teleop.run_lerobot(out, negative=False)
    for name, passed in results.items():
        print(f"[demo] {name}: {'PASS' if passed else 'FAIL'}")
    print("[demo] extra runs with negative calibration positions (reported, not judged)")
    extra = {"direct mapping": teleop.run_direct(repo, out, negative=True),
             "lerobot": teleop.run_lerobot(out, negative=True)}
    for name, passed in extra.items():
        print(f"[demo] negative positions, {name}: {'as expected' if passed else 'NOT as expected'}")
    passed = all(results.values())
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
