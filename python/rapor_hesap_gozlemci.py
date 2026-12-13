"""Kisa rapor (gozlemcili surum) icin sayilar ve sekiller.

Eski rapor_hesap.py'ye dokunmaz (uzun rapor ona bagli). Cikti:
  docs/rapor/sayilar_gozlemci.json,  docs/rapor/sekiller/g*.png
Calistir: python3 rapor_hesap_gozlemci.py
"""
import json
import os
import warnings

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch  # noqa: E402
from scipy.linalg import solve_continuous_lyapunov  # noqa: E402

import gozlemci as GZ  # noqa: E402
import gurultu as G  # noqa: E402
import takip as T  # noqa: E402
from kontrol import KUTUPLAR, Q_VARSAYILAN, kutup_yerlestir, lqr  # noqa: E402
from robot import dogrusallastir, parametreler  # noqa: E402

warnings.filterwarnings("ignore")
KOK = os.path.join(os.path.dirname(__file__), "..", "docs", "rapor")
SEK = os.path.join(KOK, "sekiller")
os.makedirs(SEK, exist_ok=True)
RENK = {"PP": "tab:blue", "LQR": "tab:orange"}
AD = {"PP": "Pole placement", "LQR": "LQR"}
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.4,
                     "savefig.dpi": 160, "savefig.bbox": "tight"})
OUT = {}


def kaydet(fig, ad):
    fig.savefig(os.path.join(SEK, ad))
    plt.close(fig)


def Lj(x, n=4):
    return np.round(np.asarray(x, dtype=float), n).tolist()


p = parametreler()
A, B = dogrusallastir(p)
C = GZ.C_Y
Kt = T.kazanclar(p)
L = GZ.gozlemci_kazanc(A)
F0 = 0.3
th0 = np.deg2rad(10)

# ---------------------------------------------------------------------------
# 1) Gozlemci tasarimi
# ---------------------------------------------------------------------------
O = np.vstack([C @ np.linalg.matrix_power(A, k) for k in range(4)])
OUT["obsv_rank"] = int(np.linalg.matrix_rank(O))
OUT["L"] = Lj(L, 3)
OUT["eig_A_LC"] = Lj(np.sort(np.linalg.eigvals(A - L @ C).real), 3)
OUT["A_LC"] = Lj(A - L @ C, 3)


def kapali(K):
    """z = [s; sh]:  zdot = Acl z + Bn n + Ez F"""
    K = np.asarray(K, dtype=float).reshape(1, 4)
    Acl = np.block([[A, -B @ K], [L @ C, A - B @ K - L @ C]])
    Bn = np.vstack([np.zeros((4, 3)), L])
    return Acl, Bn


for ad in ("PP", "LQR"):
    Acl, _ = kapali(Kt[ad])
    ev = np.sort_complex(np.linalg.eigvals(Acl))
    OUT.setdefault("eig_ayrim", {})[ad] = [f"{e.real:.2f}{e.imag:+.2f}j" for e in ev]
    OUT.setdefault("paylar_gozlemci", {})[ad] = GZ.paylar(A, B, Kt[ad], L)

# ---------------------------------------------------------------------------
# 2) Gurultu: analitik (Lyapunov) + simulasyon
# ---------------------------------------------------------------------------
W = np.diag(GZ.SIGMA_Y**2 * G.TS)
for ad in ("PP", "LQR"):
    Acl, Bn = kapali(Kt[ad])
    S = solve_continuous_lyapunov(Acl, -Bn @ W @ Bn.T)
    K = Kt[ad].reshape(1, 4)
    OUT.setdefault("lyap", {})[ad] = {
        "sigma_u_mNm": float(np.sqrt((K @ S[4:, 4:] @ K.T)[0, 0]) * 1000),
        "sigma_th_deg": float(np.rad2deg(np.sqrt(S[2, 2]))),
        "sigma_xdot_hata_mm_s": float(np.sqrt((S[1, 1] - 2 * S[1, 5] + S[5, 5])) * 1000)}

reg = {}
for ad in ("PP", "LQR"):
    for gk in (0, 1):
        reg[("goz", ad, gk)] = GZ.kosu(p, Kt[ad], L, gk, [0, 0, th0, 0])
        reg[("tam", ad, gk)] = G.kosu(p, Kt[ad], gk, [0, 0, th0, 0])
OUT["reg_tablo"] = {f"{k[0]}_{k[1]}_{k[2]}": G.performans(r, th0) for k, r in reg.items()}
r_ = reg[("goz", "LQR", 1)]
m = r_["t"] >= 3
OUT["xdot_tahmin_rms_mm_s"] = float(np.sqrt(np.mean((r_["sh"][m, 1] - r_["s"][m, 1])**2)) * 1000)

tarama = {"LQR": [], "PP": []}
for Rv in [1, 3, 10, 30, 100, 300, 1000, 3000]:
    K = lqr(A, B, Q_VARSAYILAN, np.array([[Rv]])).ravel()
    mm = G.performans(GZ.kosu(p, K, L, 1, t_son=8), 0)
    tarama["LQR"].append({"R": Rv, "rms_th": mm["rms_theta_deg"], "rms_u": mm["rms_tork_mNm"]})
for c in [0.5, 0.75, 1.0, 1.5, 2.0, 3.0]:
    K = kutup_yerlestir(A, B, KUTUPLAR * c).ravel()
    mm = G.performans(GZ.kosu(p, K, L, 1, t_son=8), 0)
    tarama["PP"].append({"olcek": c, "rms_th": mm["rms_theta_deg"], "rms_u": mm["rms_tork_mNm"]})
OUT["tarama"] = tarama

# ---------------------------------------------------------------------------
# 3) Takip ve bozucu (gozlemci ile)
# ---------------------------------------------------------------------------
E = np.array(json.load(open(os.path.join(KOK, "sayilar.json")))["E"])
for ad in ("PP", "LQR"):
    Acl, _ = kapali(Kt[ad])
    z = -np.linalg.solve(Acl, np.concatenate([E, np.zeros(4)]) * F0)
    OUT.setdefault("bozucu_analitik", {})[ad] = {
        "x_cm": float(z[0] * 100), "theta_deg": float(np.rad2deg(z[2])),
        "xhat_cm": float(z[4] * 100), "xdot_hat_mm_s": float(z[5] * 1000)}

tk = {}
for ad in ("PP", "LQR"):
    for gk in (0, 1):
        tk[("adim", ad, gk)] = GZ.kosu(p, Kt[ad], L, gk, t_son=8, ref=T.min_jerk)
        tk[("adim_I", ad, gk)] = GZ.kosu(p, Kt[ad + "_I"], L, gk, t_son=8, ref=T.min_jerk)
        tk[("sinus", ad, gk)] = GZ.kosu(p, Kt[ad], L, gk, t_son=15, ref=T.sinus_basit())
        tk[("sinus_ff", ad, gk)] = GZ.kosu(p, Kt[ad], L, gk, t_son=15, ref=T.sinus_ff(p))
    tk[("basamak", ad)] = GZ.kosu(p, Kt[ad], L, 0, t_son=8, ref=T.basamak)
    tk[("boz", ad)] = GZ.kosu(p, Kt[ad], L, 0, t_son=15, ref=T.sifir, F=(1, 100, F0))
    tk[("boz_I", ad)] = GZ.kosu(p, Kt[ad + "_I"], L, 0, t_son=15, ref=T.sifir, F=(1, 100, F0))

OUT["takip"] = {}
for ad in ("PP", "LQR"):
    for gk in (0, 1):
        OUT["takip"][f"{ad}_mj_{gk}"] = T.takip_metrik(tk[("adim", ad, gk)])
        OUT["takip"][f"{ad}_mjI_{gk}"] = T.takip_metrik(tk[("adim_I", ad, gk)])
        for k in ("sinus", "sinus_ff"):
            rr = tk[(k, ad, gk)]
            mm = rr["t"] >= 5
            OUT["takip"][f"{ad}_{k}_{gk}"] = float(np.sqrt(np.mean((rr["s"][mm, 0] - rr["x_ref"][mm])**2)) * 100)
    OUT["takip"][f"{ad}_basamak"] = T.takip_metrik(tk[("basamak", ad)])
    for k in ("boz", "boz_I"):
        rr = tk[(k, ad)]
        OUT["takip"][f"{ad}_{k}"] = {"x_son_cm": float(rr["s"][-1, 0] * 100),
                                     "x_max_cm": float(np.abs(rr["s"][:, 0]).max() * 100),
                                     "theta_son_deg": float(np.rad2deg(rr["s"][-1, 2]))}

json.dump(OUT, open(os.path.join(KOK, "sayilar_gozlemci.json"), "w"), indent=1)

# ===========================================================================
# SEKILLER
# ===========================================================================
# G02: blok diyagram (gozlemcili takip sistemi)
fig, ax = plt.subplots(figsize=(10.5, 4.3))
ax.axis("off"); ax.set_xlim(0, 10.3); ax.set_ylim(-0.35, 3.75)


def kutu(xc, yc, w, h, yazi, fc="#e8f0fb"):
    ax.add_patch(FancyBboxPatch((xc - w / 2, yc - h / 2), w, h, boxstyle="round,pad=0.03",
                                fc=fc, ec="k"))
    ax.text(xc, yc, yazi, ha="center", va="center", fontsize=10)


def ok(a, b, yazi="", dy=0.12, **kw):
    ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", lw=1.2, **kw))
    if yazi:
        ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2 + dy, yazi, ha="center", fontsize=9)


def toplam(xc, yc):
    ax.add_patch(Circle((xc, yc), 0.16, fc="w", ec="k"))
    ax.text(xc, yc, r"$\Sigma$", ha="center", va="center", fontsize=9)


Y1, Y2, Y3 = 2.7, 1.5, 0.3
kutu(0.85, Y1, 1.3, 0.7, "Reference\ngenerator")
toplam(2.3, Y1)
kutu(3.65, Y1, 0.7, 0.6, r"$K$")
toplam(4.6, Y1)
kutu(5.75, Y1, 1.0, 0.6, "Torque\nlimit", fc="#fbeee8")
kutu(7.45, Y1, 1.5, 0.8, "Nonlinear\nrobot\n" + r"$\dot s=f(s,\tau,F)$", fc="#eaf7e8")
kutu(9.3, Y2, 0.7, 0.5, r"$C$", fc="#eaf7e8")
toplam(9.3, Y3)
kutu(5.9, Y3, 2.2, 0.75, "Full-order observer\n" + r"$\dot{\hat s}=A\hat s+B\tau+L(y-C\hat s)$",
     fc="#fff6d8")
toplam(2.3, Y2)
kutu(3.15, Y2, 0.6, 0.5, r"$\int dt$", fc="#f4f4f4")
kutu(4.0, Y2, 0.5, 0.5, r"$k_i$", fc="#f4f4f4")
ok((1.5, Y1), (2.14, Y1), r"$s_{ref}$")
ok((2.46, Y1), (3.3, Y1), r"$s_{ref}-\hat s$", dy=0.15)
ok((4.0, Y1), (4.44, Y1))
ok((4.76, Y1), (5.25, Y1))
ok((6.25, Y1), (6.7, Y1), r"$\tau$")
ax.plot([8.2, 9.3], [Y1, Y1], "k", lw=1.2)
ax.text(8.75, Y1 + 0.1, r"$s$", ha="center")
ok((9.3, Y1), (9.3, Y2 + 0.25))
ok((9.3, Y2 - 0.25), (9.3, Y3 + 0.16))
ok((10.15, Y3 + 0.55), (9.43, Y3 + 0.1))
ax.text(9.55, Y3 + 0.62, r"$n$", fontsize=10)
ok((9.14, Y3), (7.0, Y3), r"$y=[x,\theta,\dot\theta]^T+n$", dy=0.1)
# tau -> gozlemci
ax.plot([6.5, 6.5], [Y1, Y3 + 0.37], "k:", lw=1.2)
ok((6.5, Y1 - 0.5), (6.5, Y3 + 0.4), ls=":")
# sh -> geri
ax.plot([4.8, 1.75, 1.75, 2.3], [Y3, Y3, Y1 - 0.85, Y1 - 0.85], "k", lw=1.2)
ok((2.3, Y1 - 0.85), (2.3, Y1 - 0.16))
ax.text(2.37, Y1 - 0.45, "−", fontsize=12)
ax.text(3.0, Y3 + 0.08, r"estimate $\hat s$", fontsize=9)
# integral: x_r - y_x
ax.plot([7.6, 7.6, 2.3], [Y3 - 0.05, -0.25, -0.25], "k", lw=1.0)
ax.plot([2.3, 2.3], [-0.25, Y3 - 0.05], "k", lw=1.0)
ax.plot([2.3, 2.3], [Y3 + 0.05, Y2 - 0.6], "k", lw=1.0)
ok((2.3, Y2 - 0.6), (2.3, Y2 - 0.16))
ax.text(4.5, -0.2, r"measured $y_x=x+n_x$", fontsize=8.5)
ax.text(2.37, Y2 - 0.5, r"$-y_x$", fontsize=9)
ax.plot([1.2, 1.2, 2.14], [Y1 - 0.35, Y2, Y2], "k", lw=1.2)
ok((1.95, Y2), (2.14, Y2))
ax.text(1.25, Y2 + 0.08, r"$x_r$", fontsize=9)
ok((2.46, Y2), (2.85, Y2))
ok((3.45, Y2), (3.75, Y2))
ax.plot([4.25, 4.6], [Y2, Y2], "k", lw=1.2)
ok((4.6, Y2), (4.6, Y1 - 0.16))
ax.text(3.53, Y2 + 0.08, r"$\xi$", fontsize=10)
ax.text(4.68, Y2 + 0.3, r"$-k_i\,\xi$" + "\n(integral design only)", fontsize=8)
ax.plot([0.85, 0.85, 4.6], [Y1 + 0.35, 3.45, 3.45], "k", lw=1.2)
ok((4.6, 3.45), (4.6, Y1 + 0.16))
ax.text(2.6, 3.52, r"feedforward $u_{ff}$", fontsize=8.5)
ax.annotate("", xy=(7.45, Y1 + 0.42), xytext=(7.45, 3.4),
            arrowprops=dict(arrowstyle="-|>", lw=1.2, color="green"))
ax.text(7.55, 3.3, r"$F$ (disturbance)", fontsize=9, color="green")
kaydet(fig, "g02_blok.png")

# G05: gurultu + gozlemci tahmini (LQR): ust theta, orta tork, alt xdot
fig, ax = plt.subplots(3, 2, figsize=(10, 7), sharex=True)
rng = np.random.default_rng(1)
for j, ad in enumerate(("PP", "LQR")):
    for k, lw, al, lab in [(("tam", ad, 1), 0.7, 0.45, "full-state measurement"),
                           (("goz", ad, 1), 1.2, 1.0, "observer")]:
        r_ = reg[k]
        mm = r_["t"] >= 3
        c = "0.55" if k[0] == "tam" else RENK[ad]
        ax[0, j].plot(r_["t"][mm], np.rad2deg(r_["s"][mm, 2]), color=c, lw=lw, alpha=al, label=lab)
        ax[1, j].plot(r_["t"][mm], 1000 * r_["u"][mm], color=c, lw=lw, alpha=al)
    r_ = reg[("goz", ad, 1)]
    mm = r_["t"] >= 3
    fark = r_["s"][mm, 1] + G.SIGMA[1] * np.repeat(rng.standard_normal(int(mm.sum() / 5) + 1), 5)[: mm.sum()]
    ax[2, j].plot(r_["t"][mm], 100 * fark, color="0.6", lw=0.6, label="encoder difference")
    ax[2, j].plot(r_["t"][mm], 100 * r_["sh"][mm, 1], color=RENK[ad], lw=1.3, label=r"observer $\hat{\dot x}$")
    ax[2, j].plot(r_["t"][mm], 100 * r_["s"][mm, 1], "k", lw=1.0, label=r"true $\dot x$")
    ax[0, j].set_title(AD[ad]); ax[0, j].legend(fontsize=7, loc="upper right")
    ax[2, j].legend(fontsize=7, loc="upper right", ncol=3); ax[2, j].set_xlabel("Time [s]")
ax[0, 0].set_ylabel(r"$\theta$ [deg]"); ax[1, 0].set_ylabel(r"$\tau$ [mN m]")
ax[2, 0].set_ylabel(r"$\dot x$ [cm/s]")
for i in range(3):
    lo = min(ax[i, 0].get_ylim()[0], ax[i, 1].get_ylim()[0])
    hi = max(ax[i, 0].get_ylim()[1], ax[i, 1].get_ylim()[1])
    ax[i, 0].set_ylim(lo, hi); ax[i, 1].set_ylim(lo, hi)
fig.suptitle(r"Upright robot with sensor noise ($t\geq3$ s), identical noise realisation")
kaydet(fig, "g05_gurultu.png")

# G07: odunlesim
fig, ax = plt.subplots(figsize=(7, 4.3))
for ad, anahtar, mk, fmt in [("LQR", "R", "s-", "R={:g}"), ("PP", "olcek", "o-", "c={:g}")]:
    xs = [d["rms_u"] for d in tarama[ad]]; ys = [d["rms_th"] for d in tarama[ad]]
    ax.plot(xs, ys, mk, color=RENK[ad], label="LQR, R swept" if ad == "LQR" else r"Pole placement, poles $\times c$")
    for d in tarama[ad]:
        ax.annotate(fmt.format(d[anahtar]), (d["rms_u"], d["rms_th"]), textcoords="offset points",
                    xytext=(5, 4 if ad == "LQR" else -9), fontsize=7)
ax.set_xscale("log"); ax.set_yscale("log")
ax.set_xlabel("RMS torque [mN m]  (actuator activity)"); ax.set_ylabel(r"RMS $\theta$ [deg]  (balance quality)")
ax.set_title("Noise trade-off with the observer (upright robot, 8 s)")
ax.legend()
kaydet(fig, "g07_odunlesim.png")

# G08: noktadan noktaya + integral
fig, ax = plt.subplots(2, 1, figsize=(8, 5.6), sharex=True)
r0 = tk[("adim", "PP", 0)]
ax[0].plot(r0["t"], 100 * r0["x_ref"], "k--", lw=1.2, label=r"$x_r$ (minimum-jerk)")
for ad in ("PP", "LQR"):
    for k, ls, lab in [("adim", "-", "reference-state"), ("adim_I", ":", "with integral action")]:
        r_ = tk[(k, ad, 1)]
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], ls, color=RENK[ad], lw=1.8, label=f"{AD[ad]}, {lab}")
        ax[1].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), ls, color=RENK[ad], lw=1.3)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=7.5, loc="lower right")
ax[1].set_ylabel(r"$\theta$ [deg]"); ax[1].set_xlabel("Time [s]")
ax[0].set_title("Point-to-point tracking 0 → 30 cm with observer and sensor noise")
kaydet(fig, "g08_takip.png")

# G10: sinus
fig, ax = plt.subplots(2, 1, figsize=(8, 5.2), sharex=True)
r0 = tk[("sinus", "PP", 0)]
ax[0].plot(r0["t"], 100 * r0["x_ref"], "k--", lw=1.2, label=r"$x_r$")
for ad in ("PP", "LQR"):
    for k, ls, lab in [("sinus", ":", "no feedforward"), ("sinus_ff", "-", "model-based feedforward")]:
        r_ = tk[(k, ad, 1)]
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], ls, color=RENK[ad], lw=1.5, label=f"{AD[ad]}, {lab}")
        ax[1].plot(r_["t"], 100 * (r_["s"][:, 0] - r_["x_ref"]), ls, color=RENK[ad], lw=1.2)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=7, ncol=2, loc="lower left")
ax[1].set_ylabel(r"$x-x_r$ [cm]"); ax[1].set_xlabel("Time [s]")
ax[0].set_title(r"Sinusoidal trajectory $x_r=0.15\sin(2\pi\,0.2\,t)$ m (observer, sensor noise)")
kaydet(fig, "g10_sinus.png")

# G11: bozucu
fig, ax = plt.subplots(2, 1, figsize=(8, 5.0), sharex=True)
for ad in ("PP", "LQR"):
    for k, ls, lab in [("boz", "--", "reference-state"), ("boz_I", "-", "with integral action")]:
        r_ = tk[(k, ad)]
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], ls, color=RENK[ad], lw=1.8, label=f"{AD[ad]}, {lab}")
        ax[1].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), ls, color=RENK[ad], lw=1.5)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=8)
ax[1].set_ylabel(r"$\theta$ [deg]"); ax[1].set_xlabel("Time [s]")
ax[0].set_title(r"Constant disturbance $F=0.3$ N from $t=1$ s, $x_r=0$ (observer)")
kaydet(fig, "g11_bozucu.png")

print(json.dumps({k: OUT[k] for k in ("L", "eig_A_LC", "obsv_rank", "eig_ayrim", "paylar_gozlemci",
                                      "lyap", "xdot_tahmin_rms_mm_s", "bozucu_analitik")}, indent=1))
for k, v in OUT["reg_tablo"].items():
    print(k, {a: round(b, 3) for a, b in v.items()})
print(json.dumps(OUT["tarama"]))
for k, v in OUT["takip"].items():
    print(k, v if not isinstance(v, dict) else {a: round(b, 3) for a, b in v.items()})
