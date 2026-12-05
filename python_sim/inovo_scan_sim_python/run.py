"""
Run any of the Inovo scan-path simulations from one place.

    python run.py                 # pick from a menu
    python run.py 4               # run option 4 straight away
    python run.py spiral_scanner  # or by name

Works from any folder: each simulation is started inside
inovo_scan_sim_python/, so the robot model in inovo_robot_model/ and the
CSV output in joint_angles_solutions/ are always found.
"""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_DIR = ROOT / "inovo_scan_sim_python"
MODEL = ROOT / "inovo_robot_model" / "inovo_990mm_fixed.urdf"

SIMS = [
    ("hemisphere",               "Hemisphere, no scanner"),
    ("hemisphere_scanner",       "Hemisphere, with the Polyga scanner"),
    ("expanding_square",         "Expanding square, no scanner"),
    ("expanding_square_scanner", "Expanding square, with the Polyga scanner"),
    ("spiral",                   "Spiral, no scanner"),
    ("spiral_scanner",           "Spiral, with the Polyga scanner"),
    ("robot_only",               "Robot model only (home pose)"),
]


def script_for(name):
    return SIM_DIR / ("robot_sim_inovo.py" if name == "robot_only" else f"sim_{name}.py")


def choose():
    if len(sys.argv) > 1:
        arg = sys.argv[1].removeprefix("sim_").removesuffix(".py")
        if arg.isdigit() and 1 <= int(arg) <= len(SIMS):
            return SIMS[int(arg) - 1][0]
        if arg in (n for n, _ in SIMS):
            return arg
        print(f"Unknown simulation '{sys.argv[1]}'.\n")

    print("Inovo scan-path simulations\n")
    for i, (_, label) in enumerate(SIMS, 1):
        print(f"  {i}. {label}")
    while True:
        pick = input(f"\nChoose 1-{len(SIMS)} (or q to quit): ").strip().lower()
        if pick in ("q", "quit", ""):
            sys.exit(0)
        if pick.isdigit() and 1 <= int(pick) <= len(SIMS):
            return SIMS[int(pick) - 1][0]
        print("Not a valid choice.")


def main():
    # Check the folders are where the code expects them
    problems = [p for p in (SIM_DIR, MODEL, MODEL.parent / "visual") if not p.exists()]
    if problems:
        print("Can't find:")
        for p in problems:
            print(f"  {p}")
        print("\nrun.py should sit in the InovoSim folder, next to "
              "inovo_scan_sim_python/ and inovo_robot_model/.")
        sys.exit(1)

    name = choose()
    script = script_for(name)
    if not script.exists():
        print(f"Can't find {script}")
        sys.exit(1)

    print(f"\nRunning {script.name} ...\n")
    # Same Python that launched run.py, run from inside the sim folder
    result = subprocess.run([sys.executable, str(script)], cwd=SIM_DIR)
    sys.exit(result.returncode)


if __name__ == "__main__":
    main()
