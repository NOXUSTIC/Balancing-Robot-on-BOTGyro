"""Allan-variance analysis of a gyro log from AllanLogger.ps1.

    python allan.py ..\\Logs\\allan-2026-12-09_2300.txt

Writes <log>.png (Allan deviation + temperature) and prints, per axis:
  ARW  - angle random walk (deg/sqrt(h)), read on the -1/2 slope at tau = 1 s
  BI   - bias instability (deg/h), minimum of the curve / 0.664
"""
import sys
import numpy as np

SAMPLES_PER_PACKET = 20


def load(path):
    """Load the longest stretch of packets. If the robot restarted mid-test its
    sequence numbers start again from 0, so the log is split at each restart."""
    segments, cur = [], ([], [], [], [])
    last = None
    for line in open(path, encoding="ascii", errors="ignore"):
        if not line.startswith("AV "):
            continue
        try:
            seq = int(line.split(" ", 2)[1])
        except (ValueError, IndexError):
            continue
        if last is not None and seq < last - 500:          # robot restarted
            segments.append(cur); cur = ([], [], [], [])
        last = seq
        cur[0].append(line)
    segments.append(cur)
    best = max(segments, key=lambda s: len(s[0]))
    if len(segments) > 1:
        print(f"  robot restarted {len(segments) - 1}x during the log; using the longest stretch "
              f"({len(best[0])} of {sum(len(s[0]) for s in segments)} packets)")
    return parse(best[0])


def parse(lines):
    seqs, micros, temps, rates = [], [], [], []
    for line in lines:
        if not line.startswith("AV "):
            continue
        parts = line.split(" ", 4)
        if len(parts) < 5:
            continue
        try:
            body = [s for s in parts[4].strip().split(";") if s]
            vals = [[int(v) for v in s.split(",")] for s in body]
        except ValueError:
            continue
        if len(vals) != SAMPLES_PER_PACKET or any(len(v) != 3 for v in vals):
            continue
        seqs.append(int(parts[1])); micros.append(int(parts[2])); temps.append(int(parts[3]) / 100.0)
        rates.append(vals)
    seqs = np.array(seqs); micros = np.array(micros, dtype=np.int64)
    rates = np.array(rates, dtype=np.float64) / 10000.0       # dps, shape (packets, 20, 3)
    order = np.argsort(seqs, kind="stable")
    seqs, micros, temps, rates = seqs[order], micros[order], np.array(temps)[order], rates[order]
    keep = np.concatenate(([True], np.diff(seqs) > 0))        # drop duplicates
    return seqs[keep], micros[keep], temps[keep], rates[keep]


def sample_rate(seqs, micros):
    # robust: median packet period over consecutive packets (micros wraps every ~71 min)
    d = np.diff(micros) & 0xFFFFFFFF
    ok = np.diff(seqs) == 1
    period = np.median(d[ok]) * 1e-6
    return SAMPLES_PER_PACKET / period


def continuous(seqs, rates):
    """One row per sample from first to last packet; lost packets filled with the axis mean."""
    n_pk = seqs[-1] - seqs[0] + 1
    full = np.empty((n_pk, SAMPLES_PER_PACKET, 3))
    full[:] = rates.reshape(-1, 3).mean(axis=0)
    full[seqs - seqs[0]] = rates
    return full.reshape(-1, 3), 1.0 - len(seqs) / n_pk


def adev(x, tau0, points=60):
    """Overlapping Allan deviation of rate samples x (dps)."""
    n = len(x)
    theta = np.concatenate(([0.0], np.cumsum(x))) * tau0
    ms = np.unique(np.logspace(0, np.log10((n - 1) // 3), points).astype(int))
    taus, devs = [], []
    for m in ms:
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        avar = np.mean(d * d) / (2.0 * (m * tau0) ** 2)
        taus.append(m * tau0); devs.append(np.sqrt(avar))
    return np.array(taus), np.array(devs)


def main(path):
    seqs, micros, temps, rates = load(path)
    if len(seqs) < 100:
        sys.exit("not enough data in " + path)
    fs = sample_rate(seqs, micros)
    tau0 = 1.0 / fs
    x, lost = continuous(seqs, rates)
    hours = len(x) * tau0 / 3600.0
    print(f"{path}\n  {len(x):,} samples, {hours:.2f} h at {fs:.1f} Hz, lost packets {lost * 100:.3f}%")
    print(f"  temperature {temps.min():.2f} .. {temps.max():.2f} C")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, axt) = plt.subplots(2, 1, figsize=(8, 8), gridspec_kw={"height_ratios": [3, 1]})
    print(f"  {'axis':4} {'ARW deg/sqrt(h)':>16} {'BI deg/h':>10} {'at tau':>8} {'noise @1s dps':>14} {'mean dps':>9}")
    for i, name in enumerate("XYZ"):
        taus, devs = adev(x[:, i], tau0)
        arw = np.interp(np.log(1.0), np.log(taus), devs) * 60.0          # sigma(1 s) in deg/s -> deg/sqrt(h)
        k = np.argmin(devs)
        bi = devs[k] / 0.664 * 3600.0
        edge = "<=" if k == len(devs) - 1 else "  "   # minimum not reached: only an upper bound
        print(f"  {name:4} {arw:16.3f} {edge}{bi:8.2f} {taus[k]:7.0f}s {np.interp(0.0, np.log(taus), devs):14.4f} {x[:, i].mean():9.4f}")
        ax.loglog(taus, devs * 3600.0, label=f"{name}: ARW {arw:.2f} deg/sqrt(h), BI {bi:.1f} deg/h")
        ax.plot(taus[k], devs[k] * 3600.0, "o", color=ax.lines[-1].get_color())
    ax.set_xlabel("averaging time tau (s)"); ax.set_ylabel("Allan deviation (deg/h)")
    ax.set_title(f"BOTGyro Allan deviation - {hours:.2f} h, {fs:.0f} Hz, robot lying still")
    ax.grid(True, which="both", alpha=0.3); ax.legend()
    t_h = ((seqs - seqs[0]) * SAMPLES_PER_PACKET * tau0) / 3600.0
    axt.plot(t_h, temps); axt.set_xlabel("time (h)"); axt.set_ylabel("temp (C)"); axt.grid(True, alpha=0.3)
    fig.tight_layout()
    out = path.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=120)
    print("  plot:", out)
    print("  ('<=' = curve still falling at the longest tau: record longer for a true bias instability)")


if __name__ == "__main__":
    main(sys.argv[1])
