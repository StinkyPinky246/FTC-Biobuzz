import csv
import math
import sys


def num(v):
    try:
        return float(v)
    except ValueError:
        return None


def segments(rows):
    out = []
    cur = None
    for r in rows:
        key = r["state"].split(" hold")[0]
        if cur is None or key != cur[0]:
            cur = (key, [])
            out.append(cur)
        cur[1].append(r)
    return out


def describe(name, seg):
    a, b = seg[0], seg[-1]
    t = num(b["t"]) - num(a["t"])
    line = f"{num(a['t']):7.2f}s  {t:5.2f}s  {name:34s}"
    pw = [sum(num(r[k]) for r in seg) / len(seg) for k in ("p_fl", "p_fr", "p_bl", "p_br")]
    line += "  pow " + " ".join(f"{p:+.2f}" for p in pw)
    if num(a["x_mm"]) is not None:
        h0 = math.radians(num(a["heading_deg"]))
        dx = num(b["x_mm"]) - num(a["x_mm"])
        dy = num(b["y_mm"]) - num(a["y_mm"])
        f = dx * math.cos(h0) + dy * math.sin(h0)
        l = -dx * math.sin(h0) + dy * math.cos(h0)
        dh = num(b["heading_deg"]) - num(a["heading_deg"])
        line += f"  fwd {f:+6.0f} left {l:+6.0f} mm  turn {dh:+6.1f} deg"
    return line


def main(path):
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        print("empty")
        return
    volts = [num(r["voltage"]) for r in rows]
    print(f"{path}: {len(rows)} rows, {num(rows[-1]['t']):.1f} s, battery {min(volts):.2f}-{max(volts):.2f} V")
    for name, seg in segments(rows):
        if len(seg) >= 3:
            print(describe(name, seg))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        main(p)
