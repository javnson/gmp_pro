"""Publication plots of the two component tests run by validate.py."""
import argparse
import csv
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

BLUE = "#285d99"
TEAL = "#008478"
INK = "#16354a"
RED = "#bb402d"
GOLD = "#b17115"
MUTED = "#657a86"


def page(title, note):
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 8.1), gridspec_kw={
        "left": .086, "right": .963, "bottom": .096, "top": .788,
        "wspace": .29, "hspace": .63,
    })
    fig.text(.04, .919, title, fontsize=18, weight="bold", color=INK)
    fig.text(.04, .865, note, fontsize=10.5, color=MUTED)
    fig.add_artist(plt.Line2D([.04, .965], [.838, .838], color="#b9ccd4", linewidth=1,
                              transform=fig.transFigure))
    for ax in axes.flat:
        ax.grid(axis="y", color="#d3dfe5", lw=.8, alpha=.78)
        ax.set_axisbelow(True)
    return fig, axes.flat


def save(fig, path):
    for ext in (".png", ".pdf"):
        fig.savefig(path.with_suffix(ext), dpi=300, facecolor="white")
    plt.close(fig)


def transient(path):
    r = np.loadtxt(path / "waveform.csv", delimiter=",", skiprows=1)
    t0, t1, vb, vp, vg, v, b, p, b1, p1, g, _ = r.T
    fig, (f, u, y, z) = page(
        "三相主电路校验    /    开环 PWM 与分段解析解",
        "20 kHz 中心对齐 PWM，每拍 8 个均匀子步并保留开关边沿。0 ms 时 SCR 从 2.5 降为 1.6。两侧电压指令在同步坐标系内保持不变。",
    )
    f.set_title("(a)  A 相电流与网强变化前后波形")
    # Thin traces retain PWM ripple on the long time scale.
    for x, c, label in [(g, INK, "并网合计"), (p, BLUE, "光伏"), (b, TEAL, "储能")]:
        f.plot(t1 * 1000, x, color=c, linewidth=.78, label=label)
    f.set(xlabel="相对网强变化时刻 (ms)", ylabel="A 相电流 (pu)", ylim=(-2.2, 2.65))
    f.legend(loc="upper right", ncol=3)
    u.set_title("(b)  相对分段解析解的电流误差")
    u.plot(t1 * 1000, (p - p1) * 1e6, color=BLUE, label="光伏")
    u.plot(t1 * 1000, (b - b1) * 1e6, color=TEAL, label="储能")
    u.set(xlabel="相对网强变化时刻 (ms)", ylabel=r"误差 ($10^{-6}$ pu)")
    u.margins(y=.22)
    u.legend(ncol=2, loc="upper right")
    for x in (f, u):
        x.axvline(0, color=RED, ls="--", lw=1.1)
        x.set_xlim(-20, 40)
    y.set_title("(c)  桥端及母线的 A 相电压")
    zoom = (t0 >= -51e-6) & (t0 < 100e-6)
    for line, c, lab, ls, lw in [(vb, TEAL, "储能桥", "-", 2.4),
                                 (vp, BLUE, "光伏桥", "--", 1.5),
                                 (v, INK, "PCC", "-", 1.0)]:
        y.step(t0[zoom] * 1e6, line[zoom], where="post", color=c, label=lab, ls=ls, lw=lw)
    y.set(ylabel="电压 (pu)", ylim=(-.48, 2.35))
    y.legend(ncol=3, loc="upper right")
    z.set_title("(d)  三个开关周期内的 A 相电流")
    z.plot(t1[zoom] * 1e6, p[zoom], color=BLUE, label="光伏")
    z.plot(t1[zoom] * 1e6, b[zoom], color=TEAL, label="储能")
    z.plot(t1[zoom][::3] * 1e6, p1[zoom][::3], "o", ms=3.7, mec=INK, mfc="white",
           label="分段解析")
    z.plot(t1[zoom][::3] * 1e6, b1[zoom][::3], "o", ms=3.7, mec=INK, mfc="white")
    z.set(ylabel="电流 (pu)", ylim=(.46, 1.08))
    z.legend(ncol=3, loc="upper right")
    for x in (y, z):
        x.axvline(0, color=RED, ls="--", lw=1)
        x.set(xlim=(-50, 100), xlabel="相对网强变化时刻 (μs)")
    save(fig, path / "plant_pwm")


def frequency(path):
    fig, (a, b, c, d) = page(
        "电路频响    /    连续 MNA 与编译求解器的对照",
        "物理相频率 1 Hz 至 5 kHz，SCR 1.6。上排为储能桥电压到光伏支路电流的传递函数，下排为 9 个传递通道中各频点的最大偏差。",
    )
    with (path / "frequency.csv").open(encoding="utf-8") as fh:
        raw = list(csv.DictReader(fh))
    with (path / "multisine.csv").open(encoding="utf-8") as fh:
        tones = [r for r in csv.DictReader(fh) if r["source"] == "vb" and r["target"] == "ip"]
    a.set_title("(a)  机间传递幅值")
    b.set_title("(b)  机间传递相位")
    c.set_title("(c)  幅值相对误差")
    d.set_title("(d)  相位绝对误差")
    for n, col in [(1, RED), (8, BLUE), (16, TEAL)]:
        data = [r for r in raw if r["case"] == "sil" and int(r["substeps"]) == n]
        f = np.unique([float(r["Hz"]) for r in data])
        err = np.asarray([[float(r["err_percent"]), float(r["err_deg"])] for r in data])
        err = err.reshape(-1, 9, 2).max(axis=1)
        for j, ax in enumerate((c, d)):
            ax.loglog(f, err[:, j], color=col, lw=2, label=f"{n} 子步")
        if n == 8:
            select = [r for r in data if r["source"] == "vb" and r["target"] == "ip"]
            for ax, what, convert in ((a, "abs", lambda x: 20 * np.log10(x)),
                                       (b, "deg", lambda x: x)):
                one = convert(np.array([float(r["mna_" + what]) for r in select]))
                two = convert(np.array([float(r["measured_" + what]) for r in tones]))
                freq = np.asarray([float(r["Hz"]) for r in tones])
                ax.semilogx(f, one, lw=2.4, c=INK, label="连续 MNA")
                ax.semilogx(freq, two, "o", mfc="white", mec=TEAL, mew=1.3, ms=5,
                            label="时域多正弦，8 子步")
    for ax in (a, b, c, d):
        ax.axvline(500, color=GOLD, ls=":", lw=1.1)
        ax.set(xlabel="物理相频率 (Hz)", xlim=(1, 5000))
        ax.legend(loc="lower left" if ax in (a, b) else "upper left", ncol=1)
    a.set_ylabel("幅值 (dB)")
    b.set_ylabel("相位 (°)")
    c.set_ylabel("最大偏差 (%)")
    d.set_ylabel("最大偏差 (°)")
    save(fig, path / "plant_frequency")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--font", default="Microsoft YaHei")
    args = parser.parse_args()
    font_manager.findfont(args.font, fallback_to_default=False)
    mpl.rcParams.update({
        "font.family": args.font, "font.size": 10, "pdf.fonttype": 42,
        "axes.unicode_minus": False, "axes.titlesize": 12, "axes.titleweight": "bold",
        "axes.titlelocation": "left", "axes.titlepad": 11,
        "axes.labelpad": 5, "axes.labelcolor": INK, "text.color": INK,
        "axes.edgecolor": "#98adb8", "xtick.color": INK, "ytick.color": INK,
        "axes.spines.top": False, "axes.spines.right": False,
        "legend.frameon": False, "legend.fontsize": 9, "legend.columnspacing": 1.25,
    })
    transient(args.out)
    frequency(args.out)

