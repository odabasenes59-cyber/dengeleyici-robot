"""Kutup yerlestirme ve LQR'yi yan yana robot animasyonu olarak oynatir.

Ust sira : robotlar (tekerlek, govde, agirlik merkezi, motor torku gostergesi)
Orta sira: gercek aci (renkli) ve sensorun olctugu aci (gri), canli
Alt sira : motor torku, canli

Kullanim:  python3 animasyon_gurultu.py [gurultu 0/1] [senaryo egik/itme]
Cikti   :  cikti/gurultu/animasyon_<senaryo>_<gurultulu|gurultusuz>.mp4
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402

from gurultu import kazanclar, kosu  # noqa: E402
from robot import parametreler  # noqa: E402

RENK = {"Kutup yerlestirme": "tab:blue", "LQR": "tab:orange"}
FPS = 30


def ciz(gurultu_ac=1, senaryo="egik", hiz=1.0):
    p = parametreler()
    R, L = p["r"], 2 * p["l"]
    if senaryo == "egik":
        s0, itme, t_son = [0, 0, np.deg2rad(10), 0], None, 6.0
        baslik = "10 derece egik baslangic"
    else:
        s0, itme, t_son = [0, 0, 0, 0], (1.0, 0.1, 2.0), 5.0
        baslik = "t = 1 s'de 2 N itme"
    sonuc = {ad: kosu(p, K, gurultu_ac, s0, t_son=t_son, itme=itme)
             for ad, K in kazanclar(p).items()}

    fig = plt.figure(figsize=(12, 8.5))
    gs = fig.add_gridspec(3, 2, height_ratios=[2.2, 1, 1])
    durum = "SENSOR GURULTULU" if gurultu_ac else "GURULTUSUZ"
    fig.suptitle(f"Dengeleyici robot: {baslik}  |  {durum}", fontsize=14,
                 fontweight="bold")
    cizimler = {}
    aci = np.linspace(0, 2 * np.pi, 40)
    tork_max = max(np.abs(r["u"]).max() for r in sonuc.values())
    th_max = max(np.rad2deg(np.abs(r["olcum"][:, 2])).max()
                 for r in sonuc.values())
    for j, (ad, r) in enumerate(sonuc.items()):
        c = RENK[ad]
        ax = fig.add_subplot(gs[0, j])
        ax.set_aspect("equal")
        ax.set_ylim(-0.03, 0.30)
        ax.axhline(0, color="k", lw=2)
        ax.set_title(ad, fontsize=13, color=c, fontweight="bold")
        ax.set_xlabel("x [m]")
        d = dict(
            ax=ax,
            tekerlek=ax.fill(R * np.cos(aci), R + R * np.sin(aci),
                             color="0.3")[0],
            jant=ax.plot([], [], "w", lw=2)[0],
            govde=ax.plot([], [], color=c, lw=9, solid_capstyle="round")[0],
            agm=ax.plot([], [], "o", mfc="yellow", mec="k", ms=9)[0],
            # motor torku gostergesi: tekerlegin ustunde yatay cubuk
            tork_bar=ax.plot([], [], color="crimson", lw=6)[0],
            etk_g=ax.text(0, 0, "  <- govde", fontsize=9),
            etk_t=ax.text(0, 0, "  <- tekerlek", fontsize=9),
            etk_a=ax.text(0, 0, "  <- agirlik merkezi", fontsize=9),
            etk_m=ax.text(0, 0, "motor torku", fontsize=9, color="crimson",
                          ha="center"),
            itme=ax.annotate("", xy=(0, 0), xytext=(0, 0),
                             arrowprops=dict(color="red", width=4,
                                             headwidth=12)),
            bilgi=ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top",
                          family="monospace", fontsize=10),
        )
        a2 = fig.add_subplot(gs[1, j])
        a2.set_xlim(0, t_son)
        lim = max(1.0, th_max * 1.1)
        a2.set_ylim(-lim if senaryo == "egik" else -lim, lim)
        a2.set_ylabel("aci [deg]")
        a2.grid(True)
        d["th_olc"] = a2.plot([], [], color="0.65", lw=0.8,
                              label="sensorun olctugu")[0]
        d["th"] = a2.plot([], [], color=c, lw=2, label="gercek")[0]
        a2.legend(loc="upper right", fontsize=8)
        a3 = fig.add_subplot(gs[2, j])
        a3.set_xlim(0, t_son)
        a3.set_ylim(-tork_max * 1.1, tork_max * 1.1)
        a3.set_ylabel("tork [N m]")
        a3.set_xlabel("Zaman [s]")
        a3.grid(True)
        d["u"] = a3.plot([], [], color="crimson", lw=0.9)[0]
        d["r"] = r
        cizimler[ad] = d
    fig.tight_layout(rect=(0, 0, 1, 0.95))

    t_kare = np.arange(0, t_son, hiz / FPS)
    os.makedirs(os.path.join(os.path.dirname(__file__), "cikti", "gurultu"),
                exist_ok=True)
    yol = os.path.join(os.path.dirname(__file__), "cikti", "gurultu",
                       f"animasyon_{senaryo}_"
                       f"{'gurultulu' if gurultu_ac else 'gurultusuz'}.mp4")
    yazici = FFMpegWriter(fps=FPS, bitrate=2500)
    with yazici.saving(fig, yol, dpi=90):
        for tk in t_kare:
            for ad, d in cizimler.items():
                r = d["r"]
                k = min(np.searchsorted(r["t"], tk), len(r["t"]) - 1)
                x, th, u = r["s"][k, 0], r["s"][k, 2], r["u"][k]
                ust = (x + L * np.sin(th), R + L * np.cos(th))
                agm = (x + p["l"] * np.sin(th), R + p["l"] * np.cos(th))
                phi = x / R
                d["tekerlek"].set_xy(np.c_[x + R * np.cos(aci),
                                           R + R * np.sin(aci)])
                d["jant"].set_data([x, x + R * np.sin(phi)],
                                   [R, R + R * np.cos(phi)])
                d["govde"].set_data([x, ust[0]], [R, ust[1]])
                d["agm"].set_data([agm[0]], [agm[1]])
                bar = u / 0.3 * 0.12            # 0.3 N m -> 12 cm cubuk
                d["tork_bar"].set_data([x, x + bar], [2.3 * R, 2.3 * R])
                d["etk_m"].set_position((x, 2.3 * R + 0.012))
                d["etk_g"].set_position(ust)
                d["etk_t"].set_position((x + R, R / 2))
                d["etk_a"].set_position(agm)
                itme_var = itme and itme[0] <= tk < itme[0] + 0.3
                if itme_var:
                    d["itme"].set_position((agm[0] - 0.12, agm[1]))
                    d["itme"].xy = (agm[0] - 0.01, agm[1])
                    d["itme"].set_visible(True)
                else:
                    d["itme"].set_visible(False)
                d["ax"].set_xlim(x - 0.3, x + 0.3)
                d["bilgi"].set_text(
                    f"t = {tk:4.2f} s\naci = {np.rad2deg(th):+5.2f} deg\n"
                    f"x  = {100 * x:+5.1f} cm\ntork = {u:+.3f} N m")
                m = r["t"] <= tk
                d["th"].set_data(r["t"][m], np.rad2deg(r["s"][m, 2]))
                d["th_olc"].set_data(r["t"][m], np.rad2deg(r["olcum"][m, 2]))
                d["u"].set_data(r["t"][m], r["u"][m])
            yazici.grab_frame()
    plt.close(fig)
    return yol


if __name__ == "__main__":
    g = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    sen = sys.argv[2] if len(sys.argv) > 2 else "egik"
    print(ciz(g, sen))
