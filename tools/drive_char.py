import csv
import math
import sys
from collections import defaultdict

WHEELS = ["FL", "FR", "BL", "BR"]
POD_TICKS_PER_MM = 19.89436789
NOMINAL_V = 12.0
LOW_V = 11.5
MARGIN = 0.95
WINDOW = (0.45, 0.9)
CURRENT_FRONT = 1.0
CURRENT_BACK = 0.4
STRAFE_CORRECTION = 1.1

KX = [0.25, 0.25, 0.25, 0.25]
KY = [-0.25, 0.25, 0.25, -0.25]
KW = [-0.25, 0.25, -0.25, 0.25]


def slope(ts, ys):
    n = len(ts)
    mt, my = sum(ts) / n, sum(ys) / n
    den = sum((t - mt) ** 2 for t in ts)
    return sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / den if den > 0 else 0.0


def solve(a, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return None
        m[col], m[piv] = m[piv], m[col]
        for r in range(n):
            if r != col:
                f = m[r][col] / m[col][col]
                for c in range(col, n + 1):
                    m[r][c] -= f * m[col][c]
    return [m[i][n] / m[i][i] for i in range(n)]


def load_segments(path):
    segs = defaultdict(lambda: {"drive": [], "stop": []})
    meta = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            s = int(r["seg"])
            meta[s] = {"motion": r["motion"], "stop_mode": r["stop_mode"],
                       "p": [float(r[k]) for k in ("p_fl", "p_fr", "p_bl", "p_br")],
                       "v": float(r["voltage"])}
            segs[s][r["phase"]].append((float(r["t"]), int(r["enc_x"]), int(r["enc_y"]), float(r["heading_rad"])))
    return segs, meta


def measure(segs, meta):
    out = []
    for s in sorted(segs):
        rows = [x for x in segs[s]["drive"] if WINDOW[0] <= x[0] <= WINDOW[1]]
        if len(rows) < 5:
            continue
        ts = [x[0] for x in rows]
        vx = slope(ts, [x[1] for x in rows]) / POD_TICKS_PER_MM
        vy = slope(ts, [x[2] for x in rows]) / POD_TICKS_PER_MM
        w = slope(ts, [x[3] for x in rows])
        stop = segs[s]["stop"]
        dpsi = math.degrees(stop[-1][3] - stop[0][3]) if len(stop) > 1 else 0.0
        peak_w = 0.0
        for a, b in zip(stop, stop[1:]):
            if b[0] > a[0]:
                peak_w = max(peak_w, abs(b[3] - a[3]) / (b[0] - a[0]))
        out.append(dict(meta[s], seg=s, vx=vx, vy=vy, w=w, stop_dpsi=dpsi, stop_peak_w=math.degrees(peak_w)))
    return out


def rows_for(m, eta, radius):
    pe = [p * m["v"] / NOMINAL_V for p in m["p"]]
    sg = [(p > 0) - (p < 0) for p in m["p"]]
    rx = [KX[i] * pe[i] for i in range(4)] + [-KX[i] * sg[i] for i in range(4)] + [0.0, -m["w"]]
    ry = [eta * KY[i] * pe[i] for i in range(4)] + [-eta * KY[i] * sg[i] for i in range(4)] + [m["w"], 0.0]
    rw = [KW[i] * pe[i] for i in range(4)] + [-KW[i] * sg[i] for i in range(4)] + [0.0, 0.0]
    return [(rx, m["vx"]), (ry, m["vy"]), (rw, radius * m["w"])]


def fit(data, eta, radius):
    eqs = [e for m in data for e in rows_for(m, eta, radius)]
    n = 10
    ata = [[0.0] * n for _ in range(n)]
    atb = [0.0] * n
    for row, y in eqs:
        for i in range(n):
            atb[i] += row[i] * y
            for j in range(n):
                ata[i][j] += row[i] * row[j]
    for i in range(n):
        ata[i][i] += 1e-6
    theta = solve(ata, atb)
    if theta is None:
        return None, float("inf"), eqs
    sse = sum((sum(r[i] * theta[i] for i in range(n)) - y) ** 2 for r, y in eqs)
    return theta, sse, eqs


def search(data):
    best = (float("inf"), None, None, None)
    etas = [0.4 + 0.05 * i for i in range(19)]
    radii = [80 + 20 * i for i in range(22)]
    for _ in range(3):
        for eta in etas:
            for radius in radii:
                theta, sse, _ = fit(data, eta, radius)
                if sse < best[0]:
                    best = (sse, theta, eta, radius)
        de = (etas[1] - etas[0]) if len(etas) > 1 else 0.05
        dr = (radii[1] - radii[0]) if len(radii) > 1 else 20
        etas = [best[2] - de + de * i / 5 for i in range(11)]
        radii = [best[3] - dr + dr * i / 5 for i in range(11)]
    return best


def body(u, eta, radius):
    vx = sum(KX[i] * u[i] for i in range(4))
    vy = eta * sum(KY[i] * u[i] for i in range(4))
    w = sum(KW[i] * u[i] for i in range(4)) / radius
    return vx, vy, w


def mix(f, s, t):
    w = [f + s + t, f - s - t, f - s + t, f + s - t]
    big = max(1.0, max(abs(x) for x in w))
    return [x / big for x in w]


def main(path):
    segs, meta = load_segments(path)
    data = measure(segs, meta)
    print("=" * 76)
    print("DRIVE CHARACTERIZATION  " + path)
    print("=" * 76)
    if not data:
        print("No usable segments.")
        sys.exit(1)

    pods_alive = any(abs(m["vx"]) > 5 or abs(m["vy"]) > 5 for m in data)
    gyro_alive = any(abs(m["w"]) > 0.05 for m in data)
    print("\n1) Sensors: odometry pods %s, Pinpoint IMU %s, %d segments"
          % ("OK" if pods_alive else "NOT MOVING", "OK" if gyro_alive else "NOT MOVING", len(data)))
    if not gyro_alive:
        print("   No heading change at all: Pinpoint is not working. Nothing to fit.")
        sys.exit(1)

    def mean_of(motion, key):
        vals = [m[key] for m in data if m["motion"] == motion]
        return sum(vals) / len(vals) if vals else 0.0

    if pods_alive:
        fwd_on_x = abs(mean_of("forward", "vx") - mean_of("backward", "vx"))
        fwd_on_y = abs(mean_of("forward", "vy") - mean_of("backward", "vy"))
        if fwd_on_y > fwd_on_x:
            for m in data:
                m["vx"], m["vy"] = m["vy"], m["vx"]
            print("   PODS SWAPPED: driving forward moves the Y pod and strafing moves the X pod.")
            print("   Swap the two pod cables on the Pinpoint (or the X/Y setup) before Pedro.")
        sx = 1.0 if mean_of("forward", "vx") - mean_of("backward", "vx") >= 0 else -1.0
        sy = 1.0 if mean_of("strafe_left", "vy") - mean_of("strafe_right", "vy") >= 0 else -1.0
        for m in data:
            m["vx"] *= sx
            m["vy"] *= sy
        print("   X pod direction: %s   Y pod direction: %s"
              % ("FORWARD" if sx > 0 else "REVERSED", "FORWARD" if sy > 0 else "REVERSED"))

    print("\n2) Measured steady motion per segment (robot frame, +x forward, +y left, +w counter-clockwise)")
    print("   seg  motion        stop   p_fl   p_fr   p_bl   p_br   vx mm/s  vy mm/s   w deg/s")
    for m in data:
        print("   %3d  %-12s  %-5s %6.2f %6.2f %6.2f %6.2f  %8.0f %8.0f %9.1f"
              % (m["seg"], m["motion"], m["stop_mode"], m["p"][0], m["p"][1], m["p"][2], m["p"][3],
                 m["vx"], m["vy"], math.degrees(m["w"])))

    if not pods_alive:
        print("\nPods are not reading, so wheel speeds cannot be solved (only rotation is known).")
        print("Fix the pod cables (X pod -> X port, Y pod -> Y port on the Pinpoint) and rerun.")
        sys.exit(1)

    sse, theta, eta, radius = search(data)
    g, c, ox, oy = theta[0:4], theta[4:8], theta[8], theta[9]
    _, _, eqs = fit(data, eta, radius)
    resid = defaultdict(list)
    for k, (row, y) in enumerate(eqs):
        resid[k % 3].append((y, sum(row[i] * theta[i] for i in range(10))))

    print("\n3) Least-squares fit: wheel speed u = g*(power*V/12) - c*sign(power)")
    print("   %d equations, 10 linear unknowns + grid search on strafe efficiency and turn radius" % len(eqs))
    for i, w in enumerate(WHEELS):
        print("   %s  g = %7.1f mm/s per unit power   c = %6.1f mm/s   (starts moving at power %.3f)"
              % (w, g[i], c[i], c[i] / g[i] if g[i] else float("nan")))
    print("   strafe efficiency eta = %.3f   (sideways speed / ideal)" % eta)
    print("   turn radius R = %.0f mm   ((track width + wheelbase) / 2, effective)" % radius)
    print("   Pinpoint offsets: X pod %.0f mm %s of center, Y pod %.0f mm %s center"
          % (abs(oy), "left" if oy >= 0 else "right", abs(ox), "in front" if ox >= 0 else "behind"))
    for k, name in enumerate(["vx", "vy", "R*w"]):
        ys = [a for a, _ in resid[k]]
        mean = sum(ys) / len(ys)
        tot = sum((a - mean) ** 2 for a in ys)
        res = sum((a - b) ** 2 for a, b in resid[k])
        print("   fit %-4s  R^2 = %.4f   rms error = %.1f mm/s" % (name, 1 - res / tot if tot else 0, math.sqrt(res / len(ys))))

    top12 = [g[i] - c[i] for i in range(4)]
    top_low = [g[i] * LOW_V / NOMINAL_V - c[i] for i in range(4)]
    slowest = min(range(4), key=lambda i: top_low[i])
    common = math.floor(MARGIN * top_low[slowest] / 10.0) * 10.0
    kv = [1.0 / g[i] for i in range(4)]
    ks = [c[i] / g[i] for i in range(4)]

    print("\n4) Top speed per wheel at full power")
    for i, w in enumerate(WHEELS):
        print("   %s  %6.0f mm/s at 12.0 V   %6.0f mm/s at %.1f V" % (w, top12[i], top_low[i], LOW_V))
    print("   Slowest: %s. Shared top speed every wheel can always hit: %.0f mm/s (%.2f m/s)"
          % (WHEELS[slowest], common, common / 1000))

    print("\n5) Optimal per-wheel power for full stick forward (12 V)")
    full = [ks[i] + kv[i] * common for i in range(4)]
    for i, w in enumerate(WHEELS):
        print("   %s  power %.3f   (kS %.4f + kV %.6f x %.0f mm/s)" % (w, full[i], ks[i], kv[i], common))
    print("   back/front power ratio = %.3f   left/right: front %.3f, back %.3f"
          % ((full[2] + full[3]) / (full[0] + full[1]), full[0] / full[1], full[2] / full[3]))

    print("\n6) What the CURRENT code does at full stick (front %.2f, back %.2f), from the model"
          % (CURRENT_FRONT, CURRENT_BACK))
    for label, cmd in (("forward", (1, 0, 0)), ("strafe right", (0, STRAFE_CORRECTION, 0)), ("turn right", (0, 0, 1))):
        wv = mix(*cmd)
        p = [wv[i] * (CURRENT_FRONT if i < 2 else CURRENT_BACK) for i in range(4)]
        u = [g[i] * p[i] - c[i] * ((p[i] > 0) - (p[i] < 0)) for i in range(4)]
        vx, vy, w = body(u, eta, radius)
        extra = ""
        if label == "turn right" and abs(w) > 1e-6:
            extra = "   -> center drifts %.0f mm/s, arc radius %.0f mm" % (math.hypot(vx, vy), math.hypot(vx, vy) / abs(w))
        print("   %-12s vx %6.0f  vy %6.0f mm/s  w %7.1f deg/s%s" % (label, vx, vy, math.degrees(w), extra))
    print("   With the fitted per-wheel values these unwanted terms are 0 by design.")

    print("\n7) Stopping (heading change after power is cut)")
    for motion in ("forward", "backward", "strafe_right", "strafe_left", "turn_right", "turn_left"):
        line = "   %-12s" % motion
        for mode in ("coast", "brake"):
            sel = [m for m in data if m["motion"] == motion and m["stop_mode"] == mode and abs(m["p"][0]) > 0.45 and abs(m["p"][0]) < 0.55]
            if sel:
                line += "   %s: turned %+6.1f deg, peak %5.0f deg/s" % (mode, sel[0]["stop_dpsi"], sel[0]["stop_peak_w"])
        print(line)

    print("\n8) Paste into RobotConstants.java")
    print("    public static final double[] WHEEL_KS = {%s};" % ", ".join("%.4f" % x for x in ks))
    print("    public static final double[] WHEEL_KV = {%s};" % ", ".join("%.7f" % x for x in kv))
    print("    public static final double DRIVE_MAX_MM_PER_S = %.1f;" % common)
    print("    public static final double STRAFE_CORRECTION = %.2f;" % min(1.5, 1.0 / eta))
    print("    public static final boolean DRIVE_FEEDFORWARD = true;")
    print("   For Pedro later: Pinpoint xOffset %.0f mm, yOffset %.0f mm (check sign convention)" % (oy, ox))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("usage: python3 tools/drive_char.py <drive_char_*.csv>")
        sys.exit(2)
    main(sys.argv[1])
