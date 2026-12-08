#!/usr/bin/env python3
"""
Turns one match's log files into a single review page (match_review_<name>.html).

USAGE (Python 3 only, no extra packages):
    py match_review.py path\\to\\RED_20261207_101500_shots.csv
    py match_review.py path\\to\\logs_folder            (uses the newest *_shots.csv in it)

The matching *_samples.csv must be next to the shots file. Both are written by the robot's
MatchLogger to /sdcard/FIRST/MatchLogs/ (copy them to the laptop first, e.g.
    adb pull /sdcard/FIRST/MatchLogs .
).

Fill in the balls_scored column (0 to 4) of the shots file by hand before running, or leave it empty.
The page works either way (unscored shots are drawn grey).

Options:
    --out FILE      where to write the page (default: next to the shots file)
    --field FILE    field image (default: field.webp next to this script)
    --demo          make demo CSVs in .\\demo and build a page from them
"""
import argparse
import base64
import csv
import json
import math
import pathlib
import random
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
OUTTAKE_JAVA = (HERE.parent.parent / "TeamCode" / "src" / "main" / "java" / "org" / "firstinspires"
                / "ftc" / "teamcode" / "Mechanisms" / "Outtake.java")
DEFAULT_TABLE = [(0, 150, 1950), (150, 165, 2010), (165, 175, 2030),
                 (175, 190, 2060), (190, 205, 2150), (205, 999, 2200)]


def num(text):
    """A float, or None for empty / NaN."""
    try:
        v = float(text)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(v) else v


def read_table():
    """The distance -> RPM table, read from Outtake.java so it can never get out of date."""
    try:
        src = OUTTAKE_JAVA.read_text(encoding="utf-8")
        found = re.findall(r"new ShooterTableEntry\(\s*([\d.]+)\s*,\s*([\w.]+)\s*,\s*([\d.]+)\s*\)", src)
        rows = []
        for lo, hi, rpm in found:
            hi_v = 999.0 if "INFINITY" in hi else float(hi)
            rows.append((float(lo), hi_v, float(rpm)))
        if rows:
            return rows
    except OSError:
        pass
    print("note: could not read Outtake.java, using the built-in table", file=sys.stderr)
    return DEFAULT_TABLE


def row_index(rows, dist):
    if dist is None:
        return 0
    for i, (lo, hi, _) in enumerate(rows):
        if lo <= dist < hi:
            return i
    return 0 if dist < rows[0][0] else len(rows) - 1


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def build_data(shots_path, samples_path, rows):
    shots_raw = read_csv(shots_path)
    samples = read_csv(samples_path) if samples_path.exists() else []
    if not samples:
        print("note: no samples file found, RPM chart and path will be empty", file=sys.stderr)

    shots = []
    for r in shots_raw:
        dist = num(r.get("hive_dist_cm"))
        tgt = num(r.get("target_rpm"))
        rmin = num(r.get("rpm_min"))
        sag = num(r.get("rpm_sag"))
        if sag is None and tgt is not None and rmin is not None:
            sag = tgt - rmin
        sc_text = (r.get("balls_scored") or "").strip()
        sc = int(float(sc_text)) if sc_text not in ("", "NaN") else None
        shots.append({
            "n": int(float(r["shot_id"])),
            "t": round((num(r.get("t_open_ms")) or 0) / 1000.0, 2),
            "x": num(r.get("x_in")), "y": num(r.get("y_in")),
            "dist": dist, "ri": row_index(rows, dist), "tgt": tgt,
            "open": num(r.get("rpm_open")), "min": rmin, "sag": sag,
            "cy": num(r.get("cycle_s")),
            "aligned": (r.get("aligned") or "").lower() == "true",
            "atSpeed": (r.get("at_speed") or "").lower() == "true",
            "speed": num(r.get("speed_in_s")), "aim": num(r.get("aim_err_deg")),
            "noTag": int(num(r.get("no_tag_presses")) or 0),
            "sc": sc,
        })

    # The first shot has no previous shot, so the robot logs no cycle time for it. For the chart, use the time
    # since PLAY instead and mark it (the page adds a * and leaves it out of the average).
    if shots and shots[0]["cy"] is None:
        shots[0]["cy"] = shots[0]["t"]
        shots[0]["cyStart"] = True

    rpm, target, path = [], [], []
    last_path_t = -1.0
    for s in samples:
        t = (num(s.get("t_ms")) or 0) / 1000.0
        a, tg = num(s.get("actual_rpm")), num(s.get("target_rpm"))
        if a is not None:
            rpm.append({"x": round(t, 2), "y": round(a, 1)})
        if tg is not None:
            target.append({"x": round(t, 2), "y": tg})
        x, y = num(s.get("x_in")), num(s.get("y_in"))
        if x is not None and y is not None and t - last_path_t >= 0.1:
            path.append([round(x, 1), round(y, 1)])
            last_path_t = t

    # How much loop time the logger itself used (columns exist from the performance-checked logger on).
    log_us = [v for v in (num(s.get("log_us")) for s in samples) if v is not None]
    loop_ms = [v for v in (num(s.get("loop_ms")) for s in samples) if v is not None and v > 0]
    perf = None
    if log_us and loop_ms:
        perf = {"logUsAvg": round(sum(log_us) / len(log_us)), "logUsMax": round(max(log_us)),
                "loopMsAvg": round(sum(loop_ms) / len(loop_ms), 1), "loopMsMax": round(max(loop_ms), 1)}

    t_end = max([p["x"] for p in rpm] + [s["t"] + 3 for s in shots] + [10])
    settings_path = shots_path.with_name(shots_path.name.replace("_shots.csv", "_settings.txt"))
    settings = settings_path.read_text(encoding="utf-8") if settings_path.exists() else ""
    return {
        "settings": settings,
        "perf": perf,
        "title": shots_path.name.replace("_shots.csv", ""),
        "rows": [[lo, hi, rpm_v] for lo, hi, rpm_v in rows],
        "shots": shots, "rpm": rpm, "target": target, "path": path, "tEnd": t_end,
    }


def image_uri(path):
    if not path.exists():
        print(f"note: field image {path} not found, using a plain background", file=sys.stderr)
        return ""
    mime = {".webp": "image/webp", ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg"}.get(
        path.suffix.lower(), "image/png")
    return f"data:{mime};base64," + base64.b64encode(path.read_bytes()).decode("ascii")


def make_demo(folder):
    """Writes a fake match in the same format the robot writes, so the script can be tried without a robot."""
    folder.mkdir(parents=True, exist_ok=True)
    rnd = random.Random(5)
    rows = read_table()
    shots_hdr = ("shot_id,t_press_ms,t_open_ms,t_close_ms,cycle_s,wait_ms,x_in,y_in,heading_deg,hive_dist_cm,"
                 "target_rpm,rpm_open,rpm_close,rpm_min,rpm_mean,rpm_sag,aligned,at_speed,speed_in_s,aim_err_deg,"
                 "no_tag_presses,balls_scored")
    samples_hdr = ("t_ms,x_in,y_in,heading_deg,stick_fwd,stick_strafe,stick_turn,target_rpm,actual_rpm,"
                   "shot_id,gate_open,hive_dist_cm,bearing_deg,intake_amps,battery_v")
    n_shots, t, shots = 12, 6.0, []
    for i in range(n_shots):
        if i:
            t += 6 + rnd.random() * 8
        x, y = 34 + rnd.random() * 28, 34 + rnd.random() * 28
        dist = round(math.hypot(x, y) * 2.54)
        tgt = rows[row_index(rows, dist)][2]
        bad = 175 <= dist < 190
        imp = (60 + rnd.random() * 40) if bad else (25 + rnd.random() * 35)
        shots.append({"t": t, "x": x, "y": y, "dist": dist, "tgt": tgt, "imp": imp})
    t_end, dt = shots[-1]["t"] + 8, 0.05
    actual, cur = 2000.0, 2000.0
    samples, series = [], []
    for k in range(int(t_end / dt) + 1):
        tm = k * dt
        for s in shots:
            if abs(tm - (s["t"] - 2)) < dt / 2:
                cur = s["tgt"]
            for o in (0.3, 0.7, 1.1):
                if abs(tm - (s["t"] + o)) < dt / 2:
                    actual -= s["imp"]
        actual += (cur - actual) * dt / 0.3
        series.append((tm, actual + (rnd.random() - 0.5) * 5, cur))
    pos = [(12.0, 108.0)]
    for s in shots:
        pos += [(s["x"], s["y"]), (12.0, 108.0)]
    for tm, a, c in series:
        seg = min(int(tm / (t_end / (len(pos) - 1))), len(pos) - 2)
        f = (tm / (t_end / (len(pos) - 1))) - seg
        px = pos[seg][0] + (pos[seg + 1][0] - pos[seg][0]) * f
        py = pos[seg][1] + (pos[seg + 1][1] - pos[seg][1]) * f
        gate = 1 if any(s["t"] <= tm <= s["t"] + 1.5 for s in shots) else 0
        sid = next((i + 1 for i, s in enumerate(shots) if s["t"] - 2 <= tm <= s["t"] + 1.5), 0)
        samples.append(f"{int(tm*1000)},{px:.2f},{py:.2f},0.0,0.00,0.00,0.00,{c:.0f},{a:.0f},{sid},{gate},NaN,NaN,2.0,12.4")
    lines = []
    for i, s in enumerate(shots):
        win = [a for tm, a, _ in series if s["t"] <= tm <= s["t"] + 1.5]
        lo = min(win)
        op = next(a for tm, a, _ in series if tm >= s["t"])
        cy = f"{s['t'] - shots[i-1]['t']:.2f}" if i else "NaN"
        score = "" if i == n_shots - 1 else str(0 if s["imp"] > 65 and rnd.random() < 0.65 else (1 if s["imp"] > 65 else rnd.choice([2, 3])))
        lines.append(f"{i+1},{int((s['t']-1.5)*1000)},{int(s['t']*1000)},{int((s['t']+1.5)*1000)},{cy},1500,"
                     f"{s['x']:.2f},{s['y']:.2f},0.0,{s['dist']},{s['tgt']:.0f},{op:.0f},{win[-1]:.0f},{lo:.0f},"
                     f"{sum(win)/len(win):.0f},{s['tgt']-lo:.0f},true,true,"
                     f"{(rnd.random() * 14 if i % 4 == 2 else rnd.random() * 1.5):.1f},{(rnd.random() - 0.5) * 3:.1f},"
                     f"{1 if i % 5 == 3 else 0},{score}")
    base = folder / "RED_demo"
    (folder / "RED_demo_samples.csv").write_text(samples_hdr + "\n" + "\n".join(samples) + "\n", encoding="utf-8")
    (folder / "RED_demo_shots.csv").write_text(shots_hdr + "\n" + "\n".join(lines) + "\n", encoding="utf-8")
    (folder / "RED_demo_settings.txt").write_text(
        "alliance=RED\nshooter_kP=0.007\nshooter_kF=2.5E-4\nrpm_tolerance=10.0\ngate_open_ms=1500\n"
        "table_min_cm,table_max_cm,rpm\n" + "\n".join(f"{lo},{hi},{r}" for lo, hi, r in rows) + "\n",
        encoding="utf-8")
    return pathlib.Path(str(base) + "_shots.csv")


def build_one(shots_path, args):
    samples_path = shots_path.with_name(shots_path.name.replace("_shots.csv", "_samples.csv"))
    data = build_data(shots_path, samples_path, read_table())
    page = (HERE / "dashboard_template.html").read_text(encoding="utf-8")
    page = page.replace("__DATA__", json.dumps(data).replace("</", "<\\/"))
    page = page.replace("__IMG__", image_uri(pathlib.Path(args.field)))
    out = pathlib.Path(args.out) if args.out else shots_path.with_name(
        shots_path.name.replace("_shots.csv", "_review.html"))
    out.write_text(page, encoding="utf-8")
    print(f"{len(data['shots'])} shots -> {out}")


# Where the match files live on the laptop: <repo>/MatchLogger/Data
DEFAULT_DATA = HERE.parent.parent / "MatchLogger" / "Data"


def main():
    ap = argparse.ArgumentParser(description="Build match review pages from MatchLogger CSV files.")
    ap.add_argument("source", nargs="?", help="a *_shots.csv file, or a folder holding them (default: MatchLogger/Data)")
    ap.add_argument("--out")
    ap.add_argument("--field", default=str(HERE / "field.webp"))
    ap.add_argument("--demo", action="store_true")
    args = ap.parse_args()

    if args.demo:
        files = [make_demo(HERE / "demo")]
    else:
        p = pathlib.Path(args.source) if args.source else DEFAULT_DATA
        if p.is_dir():
            files = sorted(p.rglob("*_shots.csv"))
            if not files:
                sys.exit(f"no *_shots.csv files in {p}")
        else:
            files = [p]
    for f in files:
        if not f.exists():
            sys.exit(f"not found: {f}")
        build_one(f, args)


if __name__ == "__main__":
    main()
