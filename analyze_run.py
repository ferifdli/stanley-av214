"""Analisis hasil uji: metrik + grafik untuk laporan.

python3 analyze_run.py runs/20261026_150000_stanley_k1.0_v0.3
python3 analyze_run.py runs/A runs/B runs/C       # bandingkan beberapa run (mis. variasi k)
Hasil: <run>/plot.png dan ringkasan metrik di terminal (+ summary.csv di folder runs).
"""
import csv
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def load(run):
    with open(os.path.join(run, "log.csv")) as f:
        rows = list(csv.DictReader(f))
    d = {k: np.array([float(r[k]) if r[k] != "" else np.nan for r in rows]) for k in rows[0]}
    return d


def osc_amp_deg(t, delta_rad, f_min=1.0):
    """Amplitudo komponen frekuensi > f_min Hz terbesar pada sinyal setir (derajat)."""
    if len(t) < 16:
        return math.nan, math.nan
    fs = 1.0 / np.median(np.diff(t))
    tu = np.arange(t[0], t[-1], 1 / fs)
    x = np.degrees(np.interp(tu, t, delta_rad))
    x = x - np.mean(x)
    X = np.fft.rfft(x * np.hanning(len(x)))
    amp = 2 * np.abs(X) / np.sum(np.hanning(len(x)))
    f = np.fft.rfftfreq(len(x), 1 / fs)
    m = f > f_min
    if not m.any():
        return math.nan, math.nan
    i = np.argmax(amp[m])
    return float(amp[m][i]), float(f[m][i])


def metrics(d):
    m = (d["armed"] > 0)
    lock = m & (d["has_lock"] > 0)
    cte = d["cte_m"][lock] * 100
    he = np.degrees(d["he_rad"][lock])
    dur = d["t"][m][-1] - d["t"][m][0] if m.sum() > 1 else 0
    out = {
        "durasi_s": round(dur, 2),
        "fps_rata2": round(1 / np.mean(d["dt"][m][1:]), 1) if m.sum() > 2 else 0,
        "lock_%": round(100 * lock.sum() / max(m.sum(), 1), 1),
        "cte_rms_cm": round(float(np.sqrt(np.mean(cte ** 2))), 2) if cte.size else math.nan,
        "cte_maks_cm": round(float(np.max(np.abs(cte))), 2) if cte.size else math.nan,
        "cte_mean_cm": round(float(np.mean(cte)), 2) if cte.size else math.nan,
        "he_rms_deg": round(float(np.sqrt(np.mean(he ** 2))), 2) if he.size else math.nan,
        "steer_std_deg": round(float(np.degrees(np.std(d["delta_sent_rad"][m]))), 2) if m.any() else math.nan,
    }
    out["steer_maks_deg"] = round(float(np.degrees(np.max(np.abs(d["delta_sent_rad"][m])))), 2) if m.any() else math.nan
    amp, fr = osc_amp_deg(d["t"][m], d["delta_sent_rad"][m])
    out["osc_amp_deg_>1Hz"] = round(amp, 2) if amp == amp else math.nan
    out["osc_frek_Hz"] = round(fr, 2) if fr == fr else math.nan
    if "latency_ms" in d and np.isfinite(d["latency_ms"][m]).any():
        lat = d["latency_ms"][m]
        lat = lat[np.isfinite(lat)]
        out["latency_mean_ms"] = round(float(np.mean(lat)), 1)
        out["latency_p95_ms"] = round(float(np.percentile(lat, 95)), 1)
        out["latency_maks_ms"] = round(float(np.max(lat)), 1)
    return out


def kak_check(mt):
    """Kriteria KAK TF4001 Regu 214 (bagian 5)."""
    res = [("CTE RMS <= 5 cm", mt["cte_rms_cm"] <= 5.0),
           ("delta tersaturasi |delta| <= 30 deg", mt["steer_maks_deg"] <= 30.0 + 1e-6),
           ("tidak ada osilasi delta > 5 deg pada > 1 Hz", not (mt["osc_amp_deg_>1Hz"] > 5.0))]
    if "latency_p95_ms" in mt:
        res.append(("latency kamera->Simulink->servo <= 200 ms (p95)", mt["latency_p95_ms"] <= 200.0))
    return res


def plot(run, d):
    m = d["armed"] > 0
    t = d["t"] - (d["t"][m][0] if m.any() else 0)
    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    ax[0].plot(t, d["cte_m"] * 100); ax[0].set_ylabel("CTE [cm]"); ax[0].axhline(0, color="k", lw=0.5)
    ax[1].plot(t, np.degrees(d["he_rad"])); ax[1].set_ylabel("Heading err [deg]"); ax[1].axhline(0, color="k", lw=0.5)
    ax[2].plot(t, np.degrees(d["delta_cmd_rad"]), label="perintah")
    ax[2].plot(t, np.degrees(d["delta_sent_rad"]), label="terkirim (rate-limit + saturasi)")
    ax[2].set_ylabel("Steer [deg]"); ax[2].legend(loc="upper right", fontsize=8)
    ax[2].axhline(30, color="r", lw=0.8, ls="--"); ax[2].axhline(-30, color="r", lw=0.8, ls="--")
    ax[0].axhspan(-5, 5, color="green", alpha=0.08)
    ax[3].plot(t, d["v_cmd_mps"], label="v [m/s]"); ax[3].step(t, d["has_lock"], label="lock", alpha=0.6)
    ax[3].set_ylabel("v / lock"); ax[3].set_xlabel("waktu sejak start [s]"); ax[3].legend(loc="upper right", fontsize=8)
    for a in ax:
        a.grid(alpha=0.3)
        if m.any():
            a.axvspan(t[m][0], t[m][-1], color="green", alpha=0.05)
    fig.suptitle(os.path.basename(run.rstrip("/")))
    fig.tight_layout()
    fig.savefig(os.path.join(run, "plot.png"), dpi=120)
    plt.close(fig)


def main():
    runs = sys.argv[1:]
    if not runs:
        raise SystemExit(__doc__)
    table = []
    for r in runs:
        d = load(r)
        plot(r, d)
        mt = metrics(d)
        table.append((os.path.basename(r.rstrip("/")), mt))
        print(os.path.basename(r.rstrip("/")))
        for k, v in mt.items():
            print(f"   {k:18s} {v}")
        for name, ok in kak_check(mt):
            print(f"   [{'LULUS' if ok else 'GAGAL'}] {name}")
    out = os.path.join(os.path.dirname(runs[0].rstrip("/")) or ".", "summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run"] + list(table[0][1]))
        for name, mt in table:
            w.writerow([name] + list(mt.values()))
    print("Ringkasan:", out)


if __name__ == "__main__":
    main()
