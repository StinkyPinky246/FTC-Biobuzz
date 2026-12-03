import csv
import math
import sys
from collections import defaultdict

WHEELS = ["FL", "FR", "BL", "BR"]
POD_TICKS_PER_MM = 19.89436789
NOMINAL_V = 12.0
LOW_V = 11.5
MARGIN = 0.95
STEADY_FROM = 0.5

KX = [0.25, 0.25, 0.25, 0.25]
KY = [-0.25, 0.25, 0.25, -0.25]
KW = [-0.25, 0.25, -0.25, 0.25]

TIED = {"cols": [0, 0, 1, 1, 2, 2, 3, 3, 4, 5], "n": 6,
        "names": ["g_front", "g_back", "c_front", "c_back", "ox", "oy"]}
FREE = {"cols": list(range(10)), "n": 10,
        "names": ["g_FL", "g_FR", "g_BL", "g_BR", "c_FL", "c_FR", "c_BL", "c_BR", "ox", "oy"]}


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
                       "v": float(r["voltage"]), "pass": int(r.get("pass") or 1)}
            segs[s][r["phase"]].append((float(r["t"]), int(r["enc_x"]), int(r["enc_y"]), float(r["heading_rad"])))
    return segs, meta


def gyro_bias(segs):
    rates = []
    for s in segs:
        tail = [x for x in segs[s]["stop"] if x[0] >= 0.45]
        if len(tail) < 5:
            continue
        dt = tail[-1][0] - tail[0][0]
        pod = math.hypot(tail[-1][1] - tail[0][1], tail[-1][2] - tail[0][2]) / POD_TICKS_PER_MM
        if dt > 0.2 and pod < 2.0:
            rates.append((tail[-1][3] - tail[0][3]) / dt)
    if not rates:
        return 0.0, 0
    rates.sort()
    return rates[len(rates) // 2], len(rates)


def measure(segs, meta, bias):
    out = []
    for s in sorted(segs):
        drive = segs[s]["drive"]
        if len(drive) < 10:
            continue
        t_end = drive[-1][0]
        rows = [x for x in drive if x[0] >= STEADY_FROM * t_end]
        ts = [x[0] for x in rows]
        vx = slope(ts, [x[1] for x in rows]) / POD_TICKS_PER_MM
        vy = slope(ts, [x[2] for x in rows]) / POD_TICKS_PER_MM
        w = slope(ts, [x[3] for x in rows]) - bias
        stop = segs[s]["stop"]
        dpsi = math.degrees(stop[-1][3] - stop[0][3] - bias * (stop[-1][0] - stop[0][0])) if len(stop) > 1 else 0.0
        peak_w = 0.0
        for a, b in zip(stop, stop[1:]):
            if b[0] > a[0]:
                peak_w = max(peak_w, abs((b[3] - a[3]) / (b[0] - a[0]) - bias))
        out.append(dict(meta[s], seg=s, vx=vx, vy=vy, w=w, stop_dpsi=dpsi, stop_peak_w=math.degrees(peak_w)))
    return out


def raw_rows(m, eta, radius, alpha=0.0):
    pe = [p * m["v"] / NOMINAL_V for p in m["p"]]
    sg = [(p > 0) - (p < 0) for p in m["p"]]
    rx = [KX[i] * pe[i] for i in range(4)] + [-KX[i] * sg[i] for i in range(4)] + [0.0, -m["w"]]
    ry = [eta * KY[i] * pe[i] for i in range(4)] + [-eta * KY[i] * sg[i] for i in range(4)] + [m["w"], 0.0]
    rw = [KW[i] * pe[i] for i in range(4)] + [-KW[i] * sg[i] for i in range(4)] + [0.0, 0.0]
    ca, sa = math.cos(alpha), math.sin(alpha)
    vx = ca * m["vx"] + sa * m["vy"]
    vy = -sa * m["vx"] + ca * m["vy"]
    rx[9] = -m["w"]
    ry[8] = m["w"]
    return [(rx, vx, 0), (ry, vy, 1), (rw, radius * m["w"], 2)]


def fit(data, eta, radius, model, alpha=0.0):
    n = model["n"]
    eqs = []
    for m in data:
        for row, y, k in raw_rows(m, eta, radius, alpha):
            r = [0.0] * n
            for j, v in enumerate(row):
                r[model["cols"][j]] += v
            eqs.append((r, y, k))
    ata = [[0.0] * n for _ in range(n)]
    atb = [0.0] * n
    for row, y, _ in eqs:
        for i in range(n):
            atb[i] += row[i] * y
            for j in range(n):
                ata[i][j] += row[i] * row[j]
    for i in range(n):
        ata[i][i] += 1e-6
    theta = solve(ata, atb)
    if theta is None:
        return None, float("inf"), eqs
    sse = sum((sum(r[i] * theta[i] for i in range(n)) - y) ** 2 for r, y, _ in eqs)
    return theta, sse, eqs


def search(data, model):
    best = (float("inf"), None, None, None, 0.0)
    etas = [0.4 + 0.05 * i for i in range(17)]
    radii = [120 + 20 * i for i in range(16)]
    alphas = [math.radians(-15 + 3 * i) for i in range(11)]
    for _ in range(3):
        for alpha in alphas:
            for eta in etas:
                for radius in radii:
                    theta, sse, _ = fit(data, eta, radius, model, alpha)
                    if sse < best[0]:
                        best = (sse, theta, eta, radius, alpha)
        de, dr, da = etas[1] - etas[0], radii[1] - radii[0], alphas[1] - alphas[0]
        etas = [best[2] - de + de * i / 3 for i in range(7)]
        radii = [best[3] - dr + dr * i / 3 for i in range(7)]
        alphas = [best[4] - da + da * i / 3 for i in range(7)]
    return best


def expand(theta, model):
    if model is TIED:
        return [theta[0], theta[0], theta[1], theta[1]], [theta[2], theta[2], theta[3], theta[3]], theta[4], theta[5]
    return theta[0:4], theta[4:8], theta[8], theta[9]


def body(u, eta, radius):
    vx = sum(KX[i] * u[i] for i in range(4))
    vy = eta * sum(KY[i] * u[i] for i in range(4))
    w = sum(KW[i] * u[i] for i in range(4)) / radius
    return vx, vy, w


def mix(f, s, t):
    w = [f + s + t, f - s - t, f - s + t, f + s - t]
    big = max(1.0, max(abs(x) for x in w))
    return [x / big for x in w]


def channel_stats(eqs, theta):
    out = {}
    for k in range(3):
        pts = [(y, sum(r[i] * theta[i] for i in range(len(theta)))) for r, y, kk in eqs if kk == k]
        ys = [a for a, _ in pts]
        mean = sum(ys) / len(ys)
        tot = sum((a - mean) ** 2 for a in ys)
        res = sum((a - b) ** 2 for a, b in pts)
        out[k] = (1 - res / tot if tot else 0.0, math.sqrt(res / len(pts)))
    return out


def main(paths):
    print("=" * 78)
    print("DRIVE CHARACTERIZATION  " + ", ".join(paths))
    print("=" * 78)
    data = []
    total_s = 0.0
    print("\n0) Gyro drift while the robot is still (subtracted before fitting)")
    for k, path in enumerate(paths):
        segs, meta = load_segments(path)
        bias, n_still = gyro_bias(segs)
        flag = "  <-- BAD IMU CALIBRATION (robot moved at INIT)" if abs(math.degrees(bias)) > 0.5 else ""
        print("   run %d: %+.2f deg/s from %d still moments%s" % (k + 1, math.degrees(bias), n_still, flag))
        for m in measure(segs, meta, bias):
            m["seg"] += 1000 * k
            m["run"] = k + 1
            data.append(m)
        total_s += sum(segs[s]["drive"][-1][0] + (segs[s]["stop"][-1][0] if segs[s]["stop"] else 0) for s in segs)
    if not data:
        print("No usable segments.")
        sys.exit(1)

    pods_alive = any(abs(m["vx"]) > 5 or abs(m["vy"]) > 5 for m in data)
    gyro_alive = any(abs(m["w"]) > 0.05 for m in data)
    print("\n1) Data: %d segments, %.1f minutes of driving. Pods %s, IMU %s"
          % (len(data), total_s / 60, "OK" if pods_alive else "NOT MOVING", "OK" if gyro_alive else "NOT MOVING"))
    if not gyro_alive or not pods_alive:
        print("   Sensors not reading. Check the Pinpoint and pod cables, then rerun.")
        sys.exit(1)

    def mean_of(motion, key):
        vals = [m[key] for m in data if m["motion"] == motion]
        return sum(vals) / len(vals) if vals else 0.0

    if abs(mean_of("forward", "vy") - mean_of("backward", "vy")) > abs(mean_of("forward", "vx") - mean_of("backward", "vx")):
        for m in data:
            m["vx"], m["vy"] = m["vy"], m["vx"]
        print("   PODS SWAPPED: forward motion is on the Y pod. Corrected here; fix the cables before Pedro.")
    sx = 1.0 if mean_of("forward", "vx") - mean_of("backward", "vx") >= 0 else -1.0
    sy = 1.0 if mean_of("strafe_left", "vy") - mean_of("strafe_right", "vy") >= 0 else -1.0
    for m in data:
        m["vx"] *= sx
        m["vy"] *= sy

    print("\n2) Steady motion per segment (last %.0f%% of each run; +x forward, +y left, +w counter-clockwise)"
          % (100 * (1 - STEADY_FROM)))
    print("   seg pass motion        stop   p_fl   p_fr   p_bl   p_br   vx mm/s  vy mm/s   w deg/s")
    for m in data:
        print("   %3d  %d   %-12s  %-5s %6.2f %6.2f %6.2f %6.2f  %8.0f %8.0f %9.1f"
              % (m["seg"], m["pass"], m["motion"], m["stop_mode"], m["p"][0], m["p"][1], m["p"][2], m["p"][3],
                 m["vx"], m["vy"], math.degrees(m["w"])))

    sse_t, th_t, eta, radius, alpha = search(data, TIED)
    sse_f, th_f, eta_f, radius_f, alpha_f = search(data, FREE)
    n_eq = 3 * len(data)
    bic_t = n_eq * math.log(sse_t / n_eq) + (TIED["n"] + 3) * math.log(n_eq)
    bic_f = n_eq * math.log(sse_f / n_eq) + (FREE["n"] + 3) * math.log(n_eq)
    g, c, ox, oy = expand(th_t, TIED)
    gf, cf, _, _ = expand(th_f, FREE)
    _, _, eqs = fit(data, eta, radius, TIED, alpha)
    stats = channel_stats(eqs, th_t)

    print("\n3) Model: wheel speed u = g*(power*V/12) - c*sign(power), FL=FR and BL=BR (same motors per pair)")
    print("   %d equations, 6 linear unknowns + grid search on strafe efficiency and turn radius" % n_eq)
    print("   FRONT pair: g = %7.1f mm/s per unit power, c = %5.1f mm/s (starts moving at power %.3f)"
          % (g[0], c[0], c[0] / g[0]))
    print("   BACK pair:  g = %7.1f mm/s per unit power, c = %5.1f mm/s (starts moving at power %.3f)"
          % (g[2], c[2], c[2] / g[2]))
    print("   back/front speed ratio = %.3f" % (g[2] / g[0]))
    print("   strafe efficiency eta = %.3f   turn radius R = %.0f mm   pods turned %+.1f deg from square"
          % (eta, radius, math.degrees(alpha)))
    print("   Pinpoint: X pod %.0f mm %s of center, Y pod %.0f mm %s center"
          % (abs(oy), "left" if oy >= 0 else "right", abs(ox), "in front of" if ox >= 0 else "behind"))
    for k, name in enumerate(["vx", "vy", "R*w"]):
        print("   fit %-4s R^2 = %.4f   rms error = %.1f mm/s" % (name, stats[k][0], stats[k][1]))

    print("\n4) Check: do left and right really match? (free per-wheel fit, for comparison only)")
    for i, w in enumerate(WHEELS):
        print("   %s  g = %7.1f  c = %6.1f" % (w, gf[i], cf[i]))
    print("   BIC tied %.1f vs free %.1f -> %s" % (bic_t, bic_f,
          "pairs match: left/right differences are noise" if bic_t <= bic_f + 6 else
          "data says left/right really differ (check wheels, rollers, gearboxes)"))

    groups = sorted(set((m["run"], m["pass"]) for m in data))
    if len(groups) > 1:
        print("\n5) Repeatability (each run and pass fitted on its own)")
        for run, p in groups:
            sub = [m for m in data if m["run"] == run and m["pass"] == p]
            th, _, _ = fit(sub, eta, radius, TIED, alpha)
            if th:
                print("   run %d pass %d: g_front %7.1f  g_back %7.1f  ratio %.3f" % (run, p, th[0], th[1], th[1] / th[0]))

    top_low = [g[i] * LOW_V / NOMINAL_V - c[i] for i in range(4)]
    common = math.floor(MARGIN * min(top_low) / 10.0) * 10.0
    kv = [1.0 / g[i] for i in range(4)]
    ks = [max(0.0, c[i] / g[i]) for i in range(4)]
    full = [ks[i] + kv[i] * common for i in range(4)]
    print("\n6) Result")
    print("   Top speed: front %.0f mm/s, back %.0f mm/s at %.1f V" % (top_low[0], top_low[2], LOW_V))
    print("   Shared top speed all four can hold: %.0f mm/s (%.2f m/s)" % (common, common / 1000))
    print("   Full stick forward at 12 V: FRONT power %.3f, BACK power %.3f  (back/front %.3f)"
          % (full[0], full[2], full[2] / full[0]))

    print("\n7) Predicted unwanted motion at full stick (model)")
    for title, scale_f, scale_b in (("old 0.40 mode", 1.0, 0.4), ("new values", None, None)):
        print("   " + title)
        for label, cmd in (("forward", (1, 0, 0)), ("strafe right", (0, 1 / eta, 0)), ("turn right", (0, 0, 1))):
            wv = mix(*cmd)
            if scale_f is None:
                p = [ks[i] * ((wv[i] > 0) - (wv[i] < 0)) + kv[i] * wv[i] * common for i in range(4)]
            else:
                p = [wv[i] * (scale_f if i < 2 else scale_b) for i in range(4)]
            u = [g[i] * p[i] - c[i] * ((p[i] > 0) - (p[i] < 0)) for i in range(4)]
            vx, vy, w = body(u, eta, radius)
            print("     %-12s vx %6.0f  vy %6.0f mm/s  w %7.1f deg/s" % (label, vx, vy, math.degrees(w)))

    print("\n8) Stopping (average heading change after power is cut)")
    for motion in ("forward", "backward", "strafe_right", "strafe_left", "turn_right", "turn_left"):
        line = "   %-12s" % motion
        for mode in ("coast", "brake"):
            sel = [m for m in data if m["motion"] == motion and m["stop_mode"] == mode]
            if sel:
                line += "   %s: %+6.1f deg, peak %5.0f deg/s" % (
                    mode, sum(m["stop_dpsi"] for m in sel) / len(sel), sum(m["stop_peak_w"] for m in sel) / len(sel))
        print(line)

    print("\n9) Paste into RobotConstants.java")
    print("    public static final double[] WHEEL_KS = {%s};" % ", ".join("%.4f" % x for x in ks))
    print("    public static final double[] WHEEL_KV = {%s};" % ", ".join("%.7f" % x for x in kv))
    print("    public static final double DRIVE_MAX_MM_PER_S = %.1f;" % common)
    print("    public static final double STRAFE_CORRECTION = %.2f;" % min(1.5, 1.0 / eta))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("usage: python3 tools/drive_char.py <drive_char_*.csv> [more runs ...]")
        sys.exit(2)
    main(sys.argv[1:])
