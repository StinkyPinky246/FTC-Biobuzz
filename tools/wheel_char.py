import csv
import math
import sys
from collections import defaultdict

WHEELS = ["FL", "FR", "BL", "BR"]
WHEEL_DIAMETER_MM = 96.0
DEFAULT_TPR = 1120.0
NOMINAL_V = 12.0
LOW_V = 11.5
PID_MARGIN = 0.95
MOVING_FRACTION = 0.03


def load(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def num(row, key):
    value = row.get(key, "")
    return float(value) if value not in ("", None) else None


def solve2(a11, a12, a22, b1, b2):
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-12:
        return None
    return (b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det


def fit_feedforward(points):
    s11 = s12 = s22 = t1 = t2 = 0.0
    for v, p in points:
        sg = math.copysign(1.0, v)
        s11 += sg * sg
        s12 += sg * v
        s22 += v * v
        t1 += sg * p
        t2 += v * p
    solved = solve2(s11, s12, s22, t1, t2)
    if solved is None:
        return None
    ks, kv = solved
    mean_p = sum(p for _, p in points) / len(points)
    ss_tot = sum((p - mean_p) ** 2 for _, p in points)
    ss_res = sum((p - (ks * math.copysign(1.0, v) + kv * v)) ** 2 for v, p in points)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    rms = math.sqrt(ss_res / len(points))
    return ks, kv, r2, rms


def smooth(values, width=5):
    half = width // 2
    out = []
    for i in range(len(values)):
        lo, hi = max(0, i - half), min(len(values), i + half + 1)
        out.append(sum(values[lo:hi]) / (hi - lo))
    return out


def analyze_stop(series):
    series.sort()
    ts = [t for t, _ in series]
    vs = smooth([v for _, v in series])
    before = [v for t, v in zip(ts, vs) if -0.3 <= t < 0]
    if not before:
        return None
    v0 = sum(before) / len(before)
    if v0 <= 1:
        return None
    t_start = ts[0]
    t_up = next((t for t, v in zip(ts, vs) if v >= 0.9 * v0), None)
    t_down = next((t for t, v in zip(ts, vs) if t >= 0 and v <= 0.1 * v0), None)
    peak_decel = 0.0
    for i in range(1, len(ts)):
        if ts[i] < 0 or ts[i] == ts[i - 1]:
            continue
        peak_decel = max(peak_decel, -(vs[i] - vs[i - 1]) / (ts[i] - ts[i - 1]))
    result = {"v0": v0, "peak_decel": peak_decel}
    result["accel"] = 0.9 * v0 / (t_up - t_start) if t_up is not None and t_up > t_start else None
    result["t_up"] = t_up - t_start if t_up is not None else None
    result["decel"] = 0.9 * v0 / t_down if t_down else None
    result["t_stop"] = t_down
    return result


def fmt(value, spec):
    return format(value, spec) if value is not None else "n/a"


def main(path):
    rows = load(path)
    moved = any((num(r, "pos") or 0) != 0 or (num(r, "vel_pos") or 0) != 0 or (num(r, "vel_hub") or 0) != 0
                for r in rows if r["kind"] in ("sweep", "stop"))
    if not moved:
        print("NO ENCODER DATA: every wheel read 0 ticks the whole run.")
        print("The motors got power, but no encoder is reporting. Check the encoder cables.")
        sys.exit(1)
    tpr = {w: DEFAULT_TPR for w in WHEELS}
    measured_tpr = False
    for r in rows:
        if r["kind"] == "tpr" and (num(r, "value") or 0) > 0:
            tpr[r["wheel"]] = num(r, "value")
            measured_tpr = True
    tpm = {w: tpr[w] / (math.pi * WHEEL_DIAMETER_MM) for w in WHEELS}

    print("=" * 72)
    print("WHEEL CHARACTERIZATION  " + path)
    print("=" * 72)
    print("\n1) Encoder ticks per wheel revolution")
    if not measured_tpr:
        print("   (hand-turn step skipped: assuming %.0f for every wheel)" % DEFAULT_TPR)
    for w in WHEELS:
        print("   %s  %7.1f ticks/rev  = %6.3f ticks/mm" % (w, tpr[w], tpm[w]))

    sweep = defaultdict(list)
    for r in rows:
        if r["kind"] == "sweep":
            power, volts, vel = num(r, "power"), num(r, "voltage"), num(r, "vel_pos")
            sweep[r["wheel"]].append((power, volts, vel / tpm[r["wheel"]]))

    print("\n2) Feedforward fit per wheel:  power*(V/12) = kS*sign(v) + kV*v")
    model = {}
    for w in WHEELS:
        data = sweep[w]
        if not data:
            continue
        vmax_seen = max(abs(v) for _, _, v in data)
        moving = [(v, p * volts / NOMINAL_V) for p, volts, v in data if abs(v) > MOVING_FRACTION * vmax_seen]
        stall = [abs(p) for p, _, v in data if abs(v) <= MOVING_FRACTION * vmax_seen]
        fit = fit_feedforward(moving)
        if fit is None:
            continue
        ks, kv, r2, rms = fit
        vmax12 = (1.0 - ks) / kv
        vmax_low = (LOW_V / NOMINAL_V - ks) / kv
        model[w] = {"ks": ks, "kv": kv, "r2": r2, "rms": rms, "vmax12": vmax12, "vmax_low": vmax_low,
                    "stall": max(stall) if stall else 0.0}
        print("   %s  kS=%.4f  kV=%.6f power/(mm/s)  R^2=%.5f  rms=%.4f  stalls up to power %.2f"
              % (w, ks, kv, r2, rms, model[w]["stall"]))
        print("       top speed: %.0f mm/s at 12.0 V, %.0f mm/s at %.1f V  (%.0f ticks/s at 12 V)"
              % (vmax12, vmax_low, LOW_V, vmax12 * tpm[w]))

    if len(model) < 4:
        print("\nNot enough sweep data for all four wheels.")
        return

    for w in WHEELS:
        pos = [(v, p * volts / NOMINAL_V) for p, volts, v in sweep[w] if v > MOVING_FRACTION * model[w]["vmax12"]]
        neg = [(v, p * volts / NOMINAL_V) for p, volts, v in sweep[w] if v < -MOVING_FRACTION * model[w]["vmax12"]]
        if len(pos) > 2 and len(neg) > 2:
            fp, fn = fit_feedforward(pos), fit_feedforward(neg)
            if fp and fn:
                print("   %s  forward kV=%.6f  reverse kV=%.6f  -> direction mismatch %.1f%%"
                      % (w, fp[1], fn[1], 100.0 * abs(fp[1] - fn[1]) / ((fp[1] + fn[1]) / 2)))

    slowest = min(WHEELS, key=lambda w: model[w]["vmax_low"])
    common = math.floor(PID_MARGIN * model[slowest]["vmax_low"] / 10.0) * 10.0
    print("\n3) Optimal shared top speed")
    print("   Slowest wheel: %s (%.0f mm/s at %.1f V)." % (slowest, model[slowest]["vmax_low"], LOW_V))
    print("   Every wheel can always reach %.0f mm/s (= %.0f%% margin for the velocity PID)."
          % (common, 100 * (1 - PID_MARGIN)))
    print("   That is %.2f m/s, %.1f in/s." % (common / 1000.0, common / 25.4))

    print("\n4) Per-wheel targets at full stick")
    for w in WHEELS:
        m = model[w]
        ticks = common * tpm[w]
        power12 = m["ks"] + m["kv"] * common
        f = 32767.0 / (m["vmax12"] * tpm[w])
        m["f"] = f
        m["power12"] = power12
        print("   %s  %6.0f ticks/s   open-loop power needed %.3f at 12 V   PIDF F=%.3f P=%.3f I=%.4f"
              % (w, ticks, power12, f, 0.1 * f, 0.01 * f))
    front = (model["FL"]["power12"] + model["FR"]["power12"]) / 2
    back = (model["BL"]["power12"] + model["BR"]["power12"]) / 2
    print("   Open-loop equivalent: back/front power ratio = %.3f  (TeleOp currently uses 0.40)" % (back / front))
    lr_front = model["FL"]["power12"] / model["FR"]["power12"]
    lr_back = model["BL"]["power12"] / model["BR"]["power12"]
    print("   Left/right ratio: front %.3f, back %.3f  (1.000 = matched)" % (lr_front, lr_back))

    stops = defaultdict(list)
    for r in rows:
        if r["kind"] == "stop":
            w, d = r["wheel"], int(r["dir"])
            stops[(r["mode"], d, w)].append((num(r, "t"), d * num(r, "vel_hub") / tpm[w]))

    results = {}
    if stops:
        print("\n5) Spin-up and stopping (wheels free on the box)")
        print("   mode  dir wheel   v0 mm/s  0->90% s  accel mm/s2  stop s  avg decel  peak decel")
        for mode in ("coast", "brake"):
            for d in (1, -1):
                for w in WHEELS:
                    if (mode, d, w) not in stops:
                        continue
                    res = analyze_stop(stops[(mode, d, w)])
                    if res is None:
                        continue
                    results[(mode, d, w)] = res
                    print("   %-5s %3d  %-4s  %8.0f  %8s  %11s  %6s  %9s  %10.0f"
                          % (mode, d, w, res["v0"], fmt(res["t_up"], ".3f"), fmt(res["accel"], ".0f"),
                             fmt(res["t_stop"], ".3f"), fmt(res["decel"], ".0f"), res["peak_decel"]))

        def pair_mean(mode, key, wheels):
            vals = [results[(mode, d, w)][key] for d in (1, -1) for w in wheels
                    if (mode, d, w) in results and results[(mode, d, w)][key] is not None]
            return sum(vals) / len(vals) if vals else None

        print("\n6) Front vs back mismatch (this is what twists the robot when you let go)")
        for mode in ("coast", "brake"):
            fs, bs = pair_mean(mode, "t_stop", ["FL", "FR"]), pair_mean(mode, "t_stop", ["BL", "BR"])
            if fs and bs:
                print("   %-5s  front stops in %.3f s, back in %.3f s -> back runs %.0f%% longer"
                      % (mode, fs, bs, 100.0 * (bs - fs) / fs))

        accels = [results[k]["accel"] for k in results if k[0] == "coast" and results[k]["accel"]]
        decels = [results[k]["decel"] for k in results if k[0] == "coast" and results[k]["decel"]]
        print("\n7) Ramp limits (TeleOp ramp units: full stick per second)")
        if accels:
            a = min(accels)
            print("   Slowest wheel spin-up: %.0f mm/s2 -> DRIVE_ACCEL_PER_S at most %.2f" % (a, 0.9 * a / common))
        if decels:
            dmin = min(decels)
            print("   Slowest wheel coast-down: %.0f mm/s2 -> DRIVE_DECEL_PER_S at most %.2f"
                  % (dmin, 0.9 * dmin / common))
            print("   (box test = no robot weight; on the floor these limits are lower, so treat them as maximums)")

    print("\n8) Paste into RobotConstants.java")
    print("    public static final double[] WHEEL_TICKS_PER_REV = {%s};"
          % ", ".join("%.1f" % tpr[w] for w in WHEELS))
    print("    public static final double[] WHEEL_VELOCITY_F = {%s};"
          % ", ".join("%.3f" % model[w]["f"] for w in WHEELS))
    print("    public static final double DRIVE_MAX_MM_PER_S = %.1f;" % common)
    print("    public static final boolean DRIVE_VELOCITY_CONTROL = true;")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("usage: python3 tools/wheel_char.py <wheel_char_*.csv>")
        sys.exit(2)
    main(sys.argv[1])
