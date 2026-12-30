#!/usr/bin/env python3
"""Download robot hand models of the SuperDex release this SDK is tested with into .superdex/."""

import argparse
import subprocess
from pathlib import Path

URL = "https://github.com/facebookresearch/project_superdex.git"
VERSION = "v1.2.0"
FOLDERS = {
    "dg5f": "dg5f_long",
    "sharpa_wave": "sharpa_wave_01",
    "wuji_hand2": "wuji_hand2_2",
}
CHECKOUT = Path(__file__).resolve().parents[1] / ".superdex"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("hands", nargs="*", default=["dg5f"],
                        help=f"{', '.join(FOLDERS)} or all (default: dg5f)")
    args = parser.parse_args()
    hands = list(FOLDERS) if "all" in args.hands else args.hands
    unknown = set(hands) - set(FOLDERS)
    if unknown:
        parser.error(f"unknown hand: {', '.join(sorted(unknown))}")

    if not CHECKOUT.exists():
        subprocess.run(["git", "-c", "advice.detachedHead=false", "clone", "-q", "--depth", "1",
                        "--branch", VERSION, "--filter=blob:none", "--sparse", URL,
                        str(CHECKOUT)], check=True)
    folders = [f"assets/bots/hands/{FOLDERS[hand]}" for hand in hands]
    subprocess.run(["git", "-C", str(CHECKOUT), "sparse-checkout", "add", *folders], check=True)
    for folder in folders:
        print(f"{CHECKOUT / folder}  (license: {CHECKOUT / folder / 'LICENSE'})")


if __name__ == "__main__":
    main()
