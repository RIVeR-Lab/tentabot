#!/usr/bin/env python3
"""Count successful episodes and compare them with Fig. 7 of the paper (successes out of 10)."""
import csv
import glob
import os
import sys

METHODS = ["TEB", "heuristic", "laser_FC", "Tentabot_FC", "laser_1DCNN_FC", "Tentabot_1DCNN_FC"]
PAPER = {
    "M1": [10, 3, 4, 3, 10, 8],
    "M2": [8, 0, 8, 9, 9, 3],
    "M3": [6, 7, 2, 4, 8, 10],
    "M4": [9, 10, 2, 9, 0, 2],
    "M5": [2, 6, 0, 1, 0, 2],
}
SCORED = METHODS[1:]


def rows(path):
    with open(path, newline="") as stream:
        return list(csv.reader(stream))


def load(folder):
    """Return (list of successes, text) of one method on one map."""
    planner = os.path.join(folder, "planner_result_log.csv")
    if os.path.exists(planner):
        data = rows(planner)[1:]
        success = [int(r[0]) for r in data]
        good = [float(r[1]) for r in data if r[0] == "1"]
        note = "outcomes " + " ".join(r[3] for r in data)
    else:
        monitors = glob.glob(os.path.join(folder, "*", "monitor.csv"))
        if not monitors:
            return [], "no result"
        # A success ends with +8 and a failure with -5 plus half of the progress in metres, so in these maps
        # the episode reward is above 5 for every success and below 2 for every failure.
        data = [r for r in rows(monitors[0])[2:] if r]
        success = [int(float(r[0]) > 3) for r in data]
        steps = [int(r[1]) for r in data]
        note = "steps " + " ".join(map(str, steps))
        good = []
        upstream = glob.glob(os.path.join(folder, "*", "testing_result_log.csv"))
        if upstream:
            log = rows(upstream[0])[1:]
            good = [float(r[1]) for r, ok in zip(log, success) if ok]
            note += "; upstream success column " + "".join(str(int(float(r[0]))) for r in log)
        times = os.path.join(folder, "step_times.csv")
        if os.path.exists(times):
            sim = sorted(float(r[1]) for r in rows(times)[1:])
            if sim:
                note += "; simulated s/step median %.3f" % sim[len(sim) // 2]
    if good:
        note += "; mean duration of successes %.1f s" % (sum(good) / len(good))
    return success, note


def main():
    if sys.argv[1] == "--one":
        success, note = load(sys.argv[2])
        print("[demo]   successes %d/%d (%s); %s" % (sum(success), len(success),
                                                     "".join(map(str, success)), note))
        return 0 if success else 1
    results = {}
    print("[demo] successes per episodes run (Fig. 7 of the paper, out of 10)")
    print("[demo] map " + "".join("%22s" % m for m in METHODS))
    for name, paper in PAPER.items():
        cells = []
        for method, reference in zip(METHODS, paper):
            success = load(os.path.join(sys.argv[1], name, method))[0]
            if success:
                results[name, method] = (10.0 * sum(success) / len(success), reference)
                cells.append("%d/%d (%d)" % (sum(success), len(success), reference))
            else:
                cells.append("- (%d)" % reference)
        print("[demo] %-4s" % name + "".join("%22s" % c for c in cells))

    scored = [abs(a - b) for (_, method), (a, b) in results.items() if method in SCORED]
    if len(scored) < len(PAPER) * len(SCORED):
        ok = len(results) > 0
        print("[demo] subset only: the checks against the paper need the 5 maps and 5 methods")
        if ok:
            print("[demo] RESULT: COMPLETED, episodes recorded for %d method-map pair(s). This shows only that"
                  " the software runs; it is not a comparison with the paper." % len(results))
        else:
            print("[demo] RESULT: FAIL (no episode was completed)")
        return 0 if ok else 1

    def rate(method, maps):
        return sum(results[m, method][0] for m in maps)

    mean = sum(scored) / len(scored)
    novel = ("M4", "M5")
    checks = {
        "A mean absolute difference %.2f <= 2.5 of 10 over 25 cells" % mean: mean <= 2.5,
        "B M4+M5: Tentabot_FC %.0f > laser_FC %.0f" % (rate("Tentabot_FC", novel), rate("laser_FC", novel)):
            rate("Tentabot_FC", novel) > rate("laser_FC", novel),
        "C M4+M5: Tentabot_1DCNN_FC %.0f > laser_1DCNN_FC %.0f" % (rate("Tentabot_1DCNN_FC", novel),
                                                                  rate("laser_1DCNN_FC", novel)):
            rate("Tentabot_1DCNN_FC", novel) > rate("laser_1DCNN_FC", novel),
        "D M3: Tentabot_1DCNN_FC %.0f is not below any other scored method" % rate("Tentabot_1DCNN_FC", ["M3"]):
            all(rate("Tentabot_1DCNN_FC", ["M3"]) >= rate(m, ["M3"]) for m in SCORED),
    }
    for text, ok in checks.items():
        print("[demo] %s  %s" % ("ok  " if ok else "FAIL", text))
    passed = all(checks.values())
    print("[demo] RESULT: " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
