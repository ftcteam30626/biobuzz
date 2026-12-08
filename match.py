"""Copy the MatchLogger files from the Control Hub, then build the review pages.

Works on Windows, macOS and Linux (Python 3 and adb on the PATH, Control Hub connected).

    Windows:      py match.py          or double-click match.cmd
    macOS/Linux:  python3 match.py

Each file is removed from the hub only after it is on this computer with the same size.
Use --keep to leave the files on the hub. The SDK's Match-0-*.txt logs are never touched.
"""
import argparse
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent
DATA = ROOT / "MatchLogger" / "Data"
BUILD = ROOT / "tools" / "match_review" / "match_review.py"
REMOTE = "/sdcard/FIRST/MatchLogs"


def adb(*args):
    return subprocess.run(["adb", *args], capture_output=True, text=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--keep", action="store_true", help="leave the files on the hub")
    args = ap.parse_args()

    if not shutil.which("adb"):
        sys.exit("adb was not found. Install Android platform-tools and add it to the PATH.")
    devices = [l for l in adb("devices").stdout.splitlines()[1:] if l.strip().endswith("device")]
    if not devices:
        sys.exit("No Control Hub found. Connect it with adb first (try: adb devices).")

    DATA.mkdir(parents=True, exist_ok=True)

    # Only the logger's own files.
    cmd = f"cd {REMOTE} && stat -c '%s %n' *_samples.csv *_shots.csv *_settings.txt 2>/dev/null"
    files = []
    for line in adb("shell", cmd).stdout.splitlines():
        m = re.match(r"^(\d+)\s+(\S+)\s*$", line.strip())
        if m:
            files.append((m.group(2), int(m.group(1))))
    if not files:
        print("No MatchLogger files on the hub.")

    for name, _ in files:
        adb("pull", f"{REMOTE}/{name}", str(DATA / name))

    bad = [n for n, size in files if not (DATA / n).exists() or (DATA / n).stat().st_size != size]
    if files:
        if bad:
            print("WARNING: these files did not copy completely, so NOTHING was deleted from the hub:", ", ".join(bad))
        elif args.keep:
            print(f"Copied {len(files)} files to {DATA}. Left them on the hub (--keep).")
        else:
            for name, _ in files:
                adb("shell", f"rm '{REMOTE}/{name}'")
            print(f"Copied {len(files)} files to {DATA} and removed them from the hub.")

    subprocess.run([sys.executable, "-I", str(BUILD), str(DATA)], check=False)


if __name__ == "__main__":
    main()
