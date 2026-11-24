"""Kontrolculeri karsilastiran grafikler -> python/cikti/*.png"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from kontrol import (KUTUPLAR, Q_VARSAYILAN, R_VARSAYILAN,  # noqa: E402
                     durum_geri_besleme, kutup_yerlestir, lqr, pid_kontrolcu,
                     referans_yaz, simule)
from robot import dogrusallastir, parametreler  # noqa: E402

BURA = os.path.dirname(os.path.abspath(__file__))
CIKTI = os.path.join(BURA, "cikti")


def karsilastir(baslik, dosya, s0, t_son, itme=None):
    p = parametreler()
    A, B = dogrusallastir(p)
    kontrolculer = {
        "LQR (tam durum)": durum_geri_besleme(lqr(A, B, Q_VARSAYILAN, R_VARSAYILAN)),
        "Kutup yerlestirme": durum_geri_besleme(kutup_yerlestir(A, B, KUTUPLAR)),
        "Sadece aci PD": pid_kontrolcu(p, ki=0.0),
        "Sadece aci PID": pid_kontrolcu(p),
    }
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for ad, k in kontrolculer.items():
        r = simule(p, k, s0, t_son, itme=itme)
        ax[0].plot(r["t"], np.rad2deg(r["s"][:, 2]), label=ad)
        ax[1].plot(r["t"], r["s"][:, 0] * 100, label=ad)
        ax[2].plot(r["t"], r["u"], label=ad)
    ax[0].set_ylabel("Govde acisi θ [°]")
    ax[1].set_ylabel("Tekerlek konumu x [cm]")
    ax[2].set_ylabel("Tork τ [N·m]")
    ax[2].axhline(p["tau_max"], color="k", ls=":", lw=1)
    ax[2].axhline(-p["tau_max"], color="k", ls=":", lw=1)
    ax[2].annotate("tork siniri ±0.5 N·m", xy=(0.02, p["tau_max"]),
                   xycoords=("axes fraction", "data"), va="bottom", fontsize=8)
    if itme:
        for a in ax:
            a.axvspan(itme[0], itme[0] + itme[1], color="red", alpha=0.15)
        ax[0].annotate(f"itme {itme[2]} N", xy=(itme[0], 0), color="red")
    ax[2].set_xlabel("Zaman [s]")
    for a in ax:
        a.grid(alpha=0.3)
    ax[0].legend(fontsize=8)
    fig.suptitle(baslik)
    fig.tight_layout()
    yol = os.path.join(CIKTI, dosya)
    fig.savefig(yol, dpi=120)
    return yol


if __name__ == "__main__":
    os.makedirs(CIKTI, exist_ok=True)
    referans_yaz(os.path.join(BURA, "referans.json"))
    print(karsilastir("10° egik baslangic", "01_10_derece.png", [0, 0, np.deg2rad(10), 0], 5.0))
    print(karsilastir("Dik dururken t=1 s'de 0.1 s boyunca 2 N itme", "02_itme.png",
                      [0, 0, 0, 0], 5.0, itme=(1.0, 0.1, 2.0)))
