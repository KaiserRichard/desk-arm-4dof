"""Run unchanged upstream FIL scenarios with isolated per-profile receipts."""

import argparse
import sys

import run_cell as cell


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=cell.NATIVE_LIBRARIES)
    args = parser.parse_args()
    fil = cell.fil
    fil.LIB_PATH = cell.NATIVE_LIBRARIES[args.profile]
    fil.LOG_DIR = cell.ROOT / "results" / f"fil_{args.profile}"
    sys.argv[1:] = []
    if args.profile == "candidate":
        sys.argv[1:] = ["--only", "joint_limit,host_loss,estop,full_reach_estop_braked,full_reach_estop_unbraked,"
                                   "full_reach_fault,host_loss_fast"]
    return fil.main()


if __name__ == "__main__":
    raise SystemExit(main())
