"""Sensor gurultusu: kutup yerlestirme ve LQR, gurultulu/gurultusuz karsilastirma.

Fikir: robotun kendisi gurultusuz hareket eder; kontrolcu ise durumu sensorden
okur ve okudugu deger gurultuludur:
    s_olculen = s_gercek + n,   tau = -K * s_olculen = -K*s - K*n
Yani torka -K*n kadar gurultu biner: kazanc buyudukce motor daha cok titrer.

Gurultu, sensor ornekleme periyodu TS boyunca sabit tutulan beyaz gurultu
(Simulink 'Band-Limited White Noise' ile ayni mantik).
"""
import numpy as np

from kontrol import (KUTUPLAR, Q_VARSAYILAN, R_VARSAYILAN, kutup_yerlestir,
                     lqr, simule)
from robot import dogrusallastir

# Sensor ornekleme periyodu (200 Hz) ve olcum gurultusu standart sapmalari.
TS = 0.005
SIGMA = np.array([
    1e-4,               # x      : enkoder, ~0.1 mm (kuantalama mertebesi)
    0.01,               # xdot   : enkoderin turevi, 0.01 m/s
    np.deg2rad(0.5),    # theta  : IMU (ivmeolcer) acisi, 0.5 derece
    np.deg2rad(0.5),    # thdot  : IMU jiroskop, 0.5 derece/s
])
T_SON = 8.0
SABIT_BOLGE = 3.0      # t >= 3 s: robot toparlandi, kalan titreme gurultuden
OTURMA_BANDI = np.deg2rad(1.0)


def kazanclar(p):
    A, B = dogrusallastir(p)
    return {"Kutup yerlestirme": kutup_yerlestir(A, B, KUTUPLAR).ravel(),
            "LQR": lqr(A, B, Q_VARSAYILAN, R_VARSAYILAN).ravel()}


def gurultulu_kontrolcu(K, gurultu_ac, tohum=1, sigma=SIGMA, ts=TS):
    """tau = -K (s + n). n her TS saniyede bir yenilenir. Ayni tohum ->
    ayni gurultu dizisi (iki kontrolcu ayni gurultuyle karsilastirilir)."""
    K = np.asarray(K, dtype=float).reshape(4)
    rng = np.random.default_rng(tohum)
    durum = {"k": -1, "n": np.zeros(4), "kayit": []}

    def kontrolcu(t, s):
        k = int(np.floor(t / ts + 1e-9))
        while durum["k"] < k:                 # yeni sensor ornegi
            durum["n"] = gurultu_ac * sigma * rng.standard_normal(4)
            durum["k"] += 1
        durum["kayit"].append(s + durum["n"])
        return float(-K @ (s + durum["n"]))

    kontrolcu.durum = durum
    return kontrolcu


def kosu(p, K, gurultu_ac, s0, t_son=T_SON, itme=None, tohum=1, dt=0.001):
    kc = gurultulu_kontrolcu(K, gurultu_ac, tohum)
    r = simule(p, kc, s0, t_son, dt=dt, itme=itme)
    olcum = np.array(kc.durum["kayit"])
    r["olcum"] = np.vstack([olcum, olcum[-1:]])[: len(r["t"])]
    return r


def performans(r, theta0):
    """Karsilastirma metrikleri (GERCEK duruma gore)."""
    t, th, x, u = r["t"], r["s"][:, 2], r["s"][:, 0], r["u"]
    disarida = np.where(np.abs(th) > OTURMA_BANDI)[0]
    oturma = t[disarida[-1]] if len(disarida) else 0.0
    sabit = t >= SABIT_BOLGE
    ters = -th.min() if theta0 > 0 else th.max()
    asim = float(max(0.0, ters) / abs(theta0) * 100) if theta0 else 0.0
    return {
        "oturma_s": float(oturma),
        # asim: one egikten baslayip ters tarafa yuzde kac gecti
        "asim_yuzde": asim,
        "max_x_cm": float(np.max(np.abs(x)) * 100),
        "rms_theta_deg": float(np.rad2deg(np.sqrt(np.mean(th[sabit] ** 2)))),
        "rms_tork_mNm": float(np.sqrt(np.mean(u[sabit] ** 2)) * 1000),
        "max_tork_Nm": float(np.max(np.abs(u))),
        "dustu": bool(r["dustu"]),
    }


def main():
    """Grafikleri ve tabloyu python/cikti/gurultu/ altina yazar."""
    import os

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from robot import parametreler

    p = parametreler()
    Ks = kazanclar(p)
    th0 = np.deg2rad(10)
    s0 = [0, 0, th0, 0]
    cikti = os.path.join(os.path.dirname(__file__), "cikti", "gurultu")
    os.makedirs(cikti, exist_ok=True)

    renk = {"Kutup yerlestirme": "tab:blue", "LQR": "tab:orange"}
    sonuc = {}
    for ad, K in Ks.items():
        for g in (0, 1):
            sonuc[(ad, g)] = kosu(p, K, g, s0)

    print(f"{'kontrolcu':<20}{'gurultu':<9}{'oturma[s]':>10}{'asim[%]':>9}"
          f"{'max x[cm]':>10}{'RMS th[deg]':>12}{'RMS tork[mNm]':>15}"
          f"{'max tork':>10}")
    satirlar = []
    for (ad, g), r in sonuc.items():
        m = performans(r, th0)
        satirlar.append((ad, g, m))
        print(f"{ad:<20}{'var' if g else 'yok':<9}{m['oturma_s']:>10.2f}"
              f"{m['asim_yuzde']:>9.1f}{m['max_x_cm']:>10.2f}"
              f"{m['rms_theta_deg']:>12.3f}{m['rms_tork_mNm']:>15.2f}"
              f"{m['max_tork_Nm']:>10.3f}")

    fig, ax = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    for (ad, g), r in sonuc.items():
        stil = dict(color=renk[ad], lw=0.8 if g else 2.0, alpha=0.6 if g else 1)
        etiket = f"{ad} ({'gurultulu' if g else 'gurultusuz'})"
        ax[0].plot(r["t"], np.rad2deg(r["s"][:, 2]), label=etiket, **stil)
        ax[1].plot(r["t"], 100 * r["s"][:, 0], **stil)
        ax[2].plot(r["t"], r["u"], **stil)
    ax[0].set_ylabel("theta [deg]"); ax[0].legend(); ax[0].set_title("Govde acisi")
    ax[1].set_ylabel("x [cm]"); ax[1].set_title("Tekerlek konumu")
    ax[2].set_ylabel("tork [N m]"); ax[2].set_title("Motor torku")
    ax[2].set_xlabel("Zaman [s]")
    for a in ax:
        a.grid(True)
    fig.tight_layout()
    fig.savefig(os.path.join(cikti, "01_karsilastirma.png"), dpi=120)
    return satirlar


if __name__ == "__main__":
    main()
