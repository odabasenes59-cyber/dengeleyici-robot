"""Tasarimdan BAGIMSIZ fizik simulatorunde (MuJoCo) dogrulama.

MuJoCo robotu kendi cok-govdeli dinamigi ve tekerlek-zemin temasi (surtunmeli
yuvarlanma) ile hesaplar; bizim Lagrange denklemlerimiz (robot.py) burada
KULLANILMAZ. Yalnizca fiziksel parametreler (kutle, boy, atalet) aynidir.
Kontrolcu + gozlemci, Python tasarim kodunun aynisidir ve olcumu (x, theta,
thetadot) MuJoCo durumundan + gurultu ekleyerek alir.

Kurulum:  pip install mujoco      Calistir: python3 mujoco_dogrulama.py
Cikti:    cikti/mujoco/*.png, cikti/mujoco/sonuclar.json
"""
import json
import os

import mujoco
import numpy as np

import gozlemci as GZ
import gurultu as G
import takip as T
from robot import parametreler

p = parametreler()
M, l, r, mw, Iw, g = p["M"], p["l"], p["r"], p["mw"], p["Iw"], p["g"]
Ib = p["Ib"]                            # govde, kutle merkezine gore
w_yari = 0.06                           # tekerlekler arasi yari mesafe

MJCF = f"""
<mujoco model="dengeleyici">
  <option timestep="0.001" gravity="0 0 -{g}" integrator="RK4"/>
  <default><geom friction="1.5 0.01 0.001" solref="0.002 1"/></default>
  <worldbody>
    <light pos="0 -1 2"/>
    <geom name="zemin" type="plane" size="5 1 0.1" rgba="0.85 0.85 0.85 1"/>
    <body name="govde" pos="0 0 {r}">
      <joint name="x" type="slide" axis="1 0 0" damping="0"/>
      <joint name="z" type="slide" axis="0 0 1"/>
      <joint name="theta" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 {l}" mass="{M}" diaginertia="{Ib} {Ib} {Ib}"/>
      <geom type="box" pos="0 0 {l}" size="0.02 0.05 {l}" contype="0" conaffinity="0"
            rgba="0.2 0.4 0.8 1" mass="0"/>
      <site name="km" pos="0 0 {l}"/>
      <body name="teker_sol" pos="0 {w_yari} 0">
        <joint name="teker_sol" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0" mass="{mw / 2}" diaginertia="{Iw / 4} {Iw / 2} {Iw / 4}"/>
        <geom type="cylinder" size="{r} 0.008" euler="90 0 0" rgba="0.15 0.15 0.15 1" mass="0"/>
      </body>
      <body name="teker_sag" pos="0 {-w_yari} 0">
        <joint name="teker_sag" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0" mass="{mw / 2}" diaginertia="{Iw / 4} {Iw / 2} {Iw / 4}"/>
        <geom type="cylinder" size="{r} 0.008" euler="90 0 0" rgba="0.15 0.15 0.15 1" mass="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor joint="teker_sol" ctrlrange="-{p['tau_max'] / 2} {p['tau_max'] / 2}" ctrllimited="true"/>
    <motor joint="teker_sag" ctrlrange="-{p['tau_max'] / 2} {p['tau_max'] / 2}" ctrllimited="true"/>
  </actuator>
</mujoco>
"""


def model_kur():
    m = mujoco.MjModel.from_xml_string(MJCF)
    return m, mujoco.MjData(m)


def kosu(K, gurultu_ac=0, theta0=0.0, t_son=8.0, ref=None, F=None, tohum=1):
    """MuJoCo'da kapali cevrim. F = (t0, sure, N): govde kutle merkezine yatay kuvvet."""
    m, d = model_kur()
    jx, jth = m.joint("x").qposadr[0], m.joint("theta").qposadr[0]
    vx, vth = m.joint("x").dofadr[0], m.joint("theta").dofadr[0]
    gid = m.body("govde").id
    d.qpos[jth] = theta0
    mujoco.mj_forward(m, d)
    kc = GZ.gozlemcili_kontrolcu(p, K, GZ.gozlemci_kazanc(_A), ref, gurultu_ac, tohum, dt=m.opt.timestep)
    n = int(round(t_son / m.opt.timestep))
    kay = {"t": [], "s": [], "u": [], "kayma": []}
    for k in range(n):
        t = d.time
        s = np.array([d.qpos[jx], d.qvel[vx], d.qpos[jth], d.qvel[vth]])
        teker_w = d.qvel[m.joint("teker_sol").dofadr[0]] + d.qvel[vth]   # mutlak tekerlek hizi
        u = kc(t, s)
        d.ctrl[:] = u / 2
        d.xfrc_applied[gid] = 0
        if F and F[0] <= t < F[0] + F[1]:
            # xfrc_applied govdenin kutle merkezine (dunya cercevesi) etki eder
            d.xfrc_applied[gid, 0] = F[2]
        mujoco.mj_step(m, d)
        kay["t"].append(t); kay["s"].append(s); kay["u"].append(u)
        kay["kayma"].append(s[1] - r * teker_w)            # yuvarlanma kosulundan sapma
        if abs(s[2]) > np.pi / 2:
            break
    out = {k: np.array(v) for k, v in kay.items()}
    out["dustu"] = bool(abs(out["s"][-1, 2]) > np.pi / 2)
    if ref:
        out["x_ref"] = np.array([ref(t)[0][0] for t in out["t"]])
    return out


from robot import dogrusallastir  # noqa: E402

_A, _B = dogrusallastir(p)


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cikti = os.path.join(os.path.dirname(__file__), "cikti", "mujoco")
    sek = os.path.join(os.path.dirname(__file__), "..", "docs", "rapor", "sekiller")
    os.makedirs(cikti, exist_ok=True)
    Kt = T.kazanclar(p)
    L = GZ.gozlemci_kazanc(_A)
    th0 = np.deg2rad(10)
    R = {}
    sonuc = {}
    for ad in ("PP", "LQR"):
        for gk in (0, 1):
            mj = kosu(Kt[ad], gk, th0)
            ds = GZ.kosu(p, Kt[ad], L, gk, [0, 0, th0, 0])
            R[("reg", ad, gk)] = (mj, ds)
            sonuc[f"reg_{ad}_{gk}"] = {"mujoco": G.performans(mj, th0), "tasarim": G.performans(ds, th0)}
        mj = kosu(Kt[ad], 0, ref=T.min_jerk)
        ds = GZ.kosu(p, Kt[ad], L, 0, ref=T.min_jerk)
        R[("mj", ad)] = (mj, ds)
        sonuc[f"mj_{ad}"] = {"mujoco": T.takip_metrik(mj), "tasarim": T.takip_metrik(ds)}
        sf = T.sinus_ff(p)
        mj = kosu(Kt[ad], 1, ref=sf, t_son=15)
        ds = GZ.kosu(p, Kt[ad], L, 1, ref=sf, t_son=15)
        R[("sin", ad)] = (mj, ds)
        sonuc[f"sinus_ff_{ad}"] = {
            k: float(np.sqrt(np.mean((v["s"][v["t"] >= 5, 0] - v["x_ref"][v["t"] >= 5])**2)) * 100)
            for k, v in (("mujoco", mj), ("tasarim", ds))}
        for anahtar, Kk in (("boz", Kt[ad]), ("boz_I", Kt[ad + "_I"])):
            mj = kosu(Kk, 0, ref=T.sifir, F=(1, 100, 0.3), t_son=15)
            ds = GZ.kosu(p, Kk, L, 0, ref=T.sifir, F=(1, 100, 0.3), t_son=15)
            R[(anahtar, ad)] = (mj, ds)
            sonuc[f"{anahtar}_{ad}"] = {k: {"x_son_cm": float(v["s"][-1, 0] * 100),
                                            "theta_son_deg": float(np.rad2deg(v["s"][-1, 2]))}
                                        for k, v in (("mujoco", mj), ("tasarim", ds))}
    # ilk ~6 ms temas oturur; sonrasinda kayma (xdot - r*w_teker)
    sonuc["max_kayma_mm_s_t>20ms"] = float(max(np.abs(v[0]["kayma"][v[0]["t"] > 0.02]).max()
                                               for v in R.values()) * 1000)
    json.dump(sonuc, open(os.path.join(cikti, "sonuclar.json"), "w"), indent=1)

    renk = {"PP": "tab:blue", "LQR": "tab:orange"}
    adl = {"PP": "Pole placement", "LQR": "LQR"}
    fig, ax = plt.subplots(2, 2, figsize=(10, 5.6), sharex="col")
    for ad in ("PP", "LQR"):
        mj, ds = R[("reg", ad, 0)]
        ax[0, 0].plot(ds["t"], np.rad2deg(ds["s"][:, 2]), color=renk[ad], lw=3, alpha=0.35)
        ax[0, 0].plot(mj["t"], np.rad2deg(mj["s"][:, 2]), "--", color=renk[ad], lw=1.4, label=adl[ad])
        ax[1, 0].plot(ds["t"], 100 * ds["s"][:, 0], color=renk[ad], lw=3, alpha=0.35)
        ax[1, 0].plot(mj["t"], 100 * mj["s"][:, 0], "--", color=renk[ad], lw=1.4)
        mj, ds = R[("mj", ad)]
        ax[0, 1].plot(ds["t"], 100 * ds["s"][:, 0], color=renk[ad], lw=3, alpha=0.35)
        ax[0, 1].plot(mj["t"], 100 * mj["s"][:, 0], "--", color=renk[ad], lw=1.4)
        mj, ds = R[("boz_I", ad)]
        ax[1, 1].plot(ds["t"], 100 * ds["s"][:, 0], color=renk[ad], lw=3, alpha=0.35)
        ax[1, 1].plot(mj["t"], 100 * mj["s"][:, 0], "--", color=renk[ad], lw=1.4)
        mj, ds = R[("boz", ad)]
        ax[1, 1].plot(ds["t"], 100 * ds["s"][:, 0], color=renk[ad], lw=3, alpha=0.2)
        ax[1, 1].plot(mj["t"], 100 * mj["s"][:, 0], ":", color=renk[ad], lw=1.4)
    tt = R[("mj", "PP")][1]["t"]
    ax[0, 1].plot(tt, [100 * T.min_jerk(t)[0][0] for t in tt], "k:", lw=1)
    ax[0, 0].plot([], [], "k", lw=3, alpha=0.35, label="design model")
    ax[0, 0].plot([], [], "k--", lw=1.4, label="MuJoCo")
    ax[0, 0].legend(fontsize=8)
    ax[0, 0].set_title(r"Regulation from $\theta_0=10^\circ$"); ax[0, 0].set_ylabel(r"$\theta$ [deg]")
    ax[1, 0].set_ylabel("x [cm]"); ax[1, 0].set_xlabel("Time [s]"); ax[0, 0].set_xlim(0, 4)
    ax[0, 1].set_title("Point-to-point tracking 0 → 30 cm"); ax[0, 1].set_ylabel("x [cm]")
    ax[1, 1].set_title("Constant 0.3 N push: without (dotted) / with integral")
    ax[1, 1].set_ylabel("x [cm]"); ax[1, 1].set_xlabel("Time [s]")
    ax[0, 1].set_xlim(0, 8)
    fig.tight_layout()
    fig.savefig(os.path.join(cikti, "01_mujoco_karsilastirma.png"), dpi=160)
    fig.savefig(os.path.join(sek, "g14_mujoco.png"), dpi=160, bbox_inches="tight")
    print(json.dumps(sonuc, indent=1))


if __name__ == "__main__":
    main()
