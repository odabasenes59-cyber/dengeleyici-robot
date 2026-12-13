"""Rapor icin TUM sayilari ve sekilleri uretir.

Cikti: docs/rapor/sayilar.json, docs/rapor/sekiller/*.png
Calistir: python3 rapor_hesap.py
"""
import json
import os
import warnings

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import sympy as sp  # noqa: E402
from matplotlib.patches import Arc, Circle, FancyArrowPatch, FancyBboxPatch  # noqa: E402
from scipy.linalg import expm, solve_continuous_are  # noqa: E402
from scipy.signal import ss2tf, tf2zpk  # noqa: E402

import gurultu as G  # noqa: E402
import takip as T  # noqa: E402
from kontrol import KUTUPLAR, Q_VARSAYILAN, R_VARSAYILAN, lqr  # noqa: E402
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


def L(x, n=4):
    """numpy -> liste (json)"""
    return np.round(np.asarray(x, dtype=float), n).tolist()


p = parametreler()
A, B = dogrusallastir(p)
OUT["p"] = {k: float(v) for k, v in p.items()}

# ---------------------------------------------------------------------------
# 1) Sembolik Lagrange turetmesi (rapordaki denklemlerin dogrulamasi)
# ---------------------------------------------------------------------------
t = sp.symbols("t")
M, m_w, l, r, g, I_b, I_w = sp.symbols("M m_w l r g I_b I_w", positive=True)
x = sp.Function("x")(t)
th = sp.Function("theta")(t)
tau, F = sp.symbols("tau F")
xd, thd = x.diff(t), th.diff(t)
xb = x + l * sp.sin(th)
zb = r + l * sp.cos(th)
Tk = (sp.Rational(1, 2) * M * (xb.diff(t)**2 + zb.diff(t)**2)
      + sp.Rational(1, 2) * I_b * thd**2
      + sp.Rational(1, 2) * m_w * xd**2
      + sp.Rational(1, 2) * I_w * (xd / r)**2)
V = M * g * zb
Lag = sp.simplify(Tk - V)
Qx = tau / r + F
Qth = -tau + F * l * sp.cos(th)
eq_x = sp.simplify(Lag.diff(xd).diff(t) - Lag.diff(x) - Qx)
eq_th = sp.simplify(Lag.diff(thd).diff(t) - Lag.diff(th) - Qth)
# robot.py ile ayni mi? (a11 xdd + M l c thdd - M l s thd^2 = tau/r + F)
xdd, thdd = x.diff(t, 2), th.diff(t, 2)
a11 = M + m_w + I_w / r**2
a22 = I_b + M * l**2
bek_x = a11 * xdd + M * l * sp.cos(th) * thdd - M * l * sp.sin(th) * thd**2 - Qx
bek_th = M * l * sp.cos(th) * xdd + a22 * thdd - M * g * l * sp.sin(th) - Qth
OUT["lagrange_dogru"] = bool(sp.simplify(eq_x - bek_x) == 0
                             and sp.simplify(eq_th - bek_th) == 0)
OUT["T_kinetik_genis"] = str(sp.simplify(sp.expand(Tk)))

# ---------------------------------------------------------------------------
# 2) Dogrusal model, ozdegerler, kontrol edilebilirlik, transfer fonksiyonlari
# ---------------------------------------------------------------------------
a11n = p["M"] + p["mw"] + p["Iw"] / p["r"]**2
a22n = p["Ib"] + p["M"] * p["l"]**2
Dn = a11n * a22n - (p["M"] * p["l"])**2
OUT["a11"], OUT["a22"], OUT["D"] = a11n, a22n, Dn
OUT["A"], OUT["B"] = L(A, 4), L(B.ravel(), 4)
OUT["eig_A"] = L(np.sort(np.linalg.eigvals(A).real), 4)
A_s, _ = dogrusallastir(p, np.array([0, 0, np.pi, 0]))
OUT["eig_A_sarkik"] = [str(np.round(e, 3)) for e in np.linalg.eigvals(A_s)]
Cm = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(4)])
OUT["Ctrb"] = L(Cm, 2)
OUT["Ctrb_rank"] = int(np.linalg.matrix_rank(Cm))
OUT["Ctrb_det"] = float(np.linalg.det(Cm))
OUT["Ctrb_cond"] = float(np.linalg.cond(Cm))
# yalniz theta ve x olculurse gozlenebilirlik
Cy = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
Om = np.vstack([Cy @ np.linalg.matrix_power(A, k) for k in range(4)])
OUT["Obsv_rank_x_theta"] = int(np.linalg.matrix_rank(Om))
Cth = np.array([[0, 0, 1, 0]], float)
Om2 = np.vstack([Cth @ np.linalg.matrix_power(A, k) for k in range(4)])
OUT["Obsv_rank_theta"] = int(np.linalg.matrix_rank(Om2))
tfs = {}
for ad, Ci in [("x", [1, 0, 0, 0]), ("theta", [0, 0, 1, 0])]:
    num, den = ss2tf(A, B, np.array([Ci], float), np.zeros((1, 1)))
    z, pz, k = tf2zpk(num[0], den)
    z = z[np.abs(z) < 1e6]
    tfs[ad] = {"num": L(num[0], 3), "den": L(den, 3),
               "zeros": L(np.sort(z.real), 3), "poles": L(np.sort(pz.real), 3)}
OUT["tf"] = tfs
# x/tau sifiri analitik: num ~ (a22/r + M l) s^2 - M g l / r -> z = sqrt(M g l / (a22 + M l r))
OUT["nmp_zero"] = float(np.sqrt(p["M"] * p["g"] * p["l"] / (a22n + p["M"] * p["l"] * p["r"])))

# ---------------------------------------------------------------------------
# 3) Kutup yerlestirme: katsayi esleme (sembolik) + Ackermann
# ---------------------------------------------------------------------------
s = sp.symbols("s")
k1, k2, k3, k4 = sp.symbols("k1:5")
a23, a43, b2, b4 = sp.symbols("a_23 a_43 b_2 b_4")
As = sp.Matrix([[0, 1, 0, 0], [0, 0, a23, 0], [0, 0, 0, 1], [0, 0, a43, 0]])
Bs = sp.Matrix([0, b2, 0, b4])
Ks = sp.Matrix([[k1, k2, k3, k4]])
kp = sp.expand((s * sp.eye(4) - (As - Bs * Ks)).det())
kp_coef = sp.Poly(kp, s).all_coeffs()
OUT["kp_sembolik"] = [sp.latex(sp.factor_terms(c)) for c in kp_coef]
istenen = sp.expand(sp.prod([s - float(q) for q in KUTUPLAR]))
ist_coef = [float(c) for c in sp.Poly(istenen, s).all_coeffs()]
OUT["kp_istenen"] = ist_coef
sayisal = {a23: A[1, 2], a43: A[3, 2], b2: B[1, 0], b4: B[3, 0]}
denk = [sp.Eq(kp_coef[i].subs(sayisal), ist_coef[i]) for i in range(1, 5)]
coz = sp.solve(denk, [k1, k2, k3, k4])
K_pp = np.array([float(coz[k]) for k in (k1, k2, k3, k4)])
OUT["K_pp"] = L(K_pp, 5)
OUT["kp_denklemler"] = [sp.latex(sp.Eq(sp.N(d.lhs, 6), d.rhs)) for d in denk]
phiA = sum(c * np.linalg.matrix_power(A, 4 - i) for i, c in enumerate(ist_coef))
K_ack = np.array([0, 0, 0, 1.0]) @ np.linalg.inv(Cm) @ phiA
OUT["phiA"] = L(phiA, 1)
OUT["Ctrb_inv"] = L(np.linalg.inv(Cm), 6)
OUT["K_ack"] = L(K_ack, 5)
OUT["eig_pp"] = L(np.sort(np.linalg.eigvals(A - B @ K_pp[None, :]).real), 4)

# ---------------------------------------------------------------------------
# 4) LQR: Riccati, Hamilton matrisi, R=1 karsilastirmasi
# ---------------------------------------------------------------------------
Q, R = Q_VARSAYILAN, R_VARSAYILAN
P = solve_continuous_are(A, B, Q, R)
K_lqr = (np.linalg.solve(R, B.T @ P)).ravel()
are_res = A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T) @ P + Q
OUT["P"] = L(P, 5)
OUT["P_eig"] = L(np.linalg.eigvalsh(P), 5)
OUT["K_lqr"] = L(K_lqr, 5)
OUT["are_residual"] = float(np.abs(are_res).max())
OUT["eig_lqr"] = [str(np.round(e, 3)) for e in np.sort_complex(np.linalg.eigvals(A - B @ K_lqr[None, :]))]
H = np.block([[A, -B @ np.linalg.solve(R, B.T)], [-Q, -A.T]])
OUT["eig_H"] = [str(np.round(e, 3)) for e in np.sort_complex(np.linalg.eigvals(H))]
K_r1 = lqr(A, B, Q, np.array([[1.0]])).ravel()
OUT["K_lqr_R1"] = L(K_r1, 4)
OUT["eig_lqr_R1"] = [str(np.round(e, 2)) for e in np.sort_complex(np.linalg.eigvals(A - B @ K_r1[None, :]))]
OUT["J_10deg"] = {}
s0 = np.array([0, 0, np.deg2rad(10), 0])
OUT["J_10deg"]["LQR"] = float(s0 @ P @ s0)
# PP icin ayni maliyet: Lyapunov (A-BK)^T X + X (A-BK) + Q + K^T R K = 0
from scipy.linalg import solve_continuous_lyapunov  # noqa: E402
Acl = A - B @ K_pp[None, :]
Xpp = solve_continuous_lyapunov(Acl.T, -(Q + K_pp[:, None] * R[0, 0] @ K_pp[None, :]))
OUT["J_10deg"]["PP"] = float(s0 @ Xpp @ s0)


# ---------------------------------------------------------------------------
# 5) Kararlilik paylari: kazanc carpani araligi, faz payi, gecikme payi
# ---------------------------------------------------------------------------
def paylar(K):
    K = np.asarray(K).reshape(1, 4)
    al = np.linspace(0.01, 20, 20000)
    kar = np.array([np.max(np.linalg.eigvals(A - a * B @ K).real) < 0 for a in al])
    ic = al[kar]
    w = np.logspace(-2, 3, 200000)
    Lw = np.array([(K @ np.linalg.solve(1j * wi * np.eye(4) - A, B))[0, 0] for wi in w])
    mag = np.abs(Lw)
    idx = np.where(np.diff(np.sign(mag - 1)))[0]
    pm, wc = [], []
    for i in idx:
        ph = np.angle(Lw[i], deg=True)
        pm.append(((ph + 180) % 360 + 360) % 360)    # 1 + L = 0 -> -180
        wc.append(w[i])
    pm = np.array(pm)
    pm = np.where(pm > 180, 360 - pm, pm)
    j = int(np.argmin(pm))
    return {"alpha_min": float(ic.min()), "alpha_max": float(ic.max()),
            "GM_alt_dB": float(20 * np.log10(ic.min())),
            "PM_deg": float(pm[j]), "w_c": float(wc[j]),
            "gecikme_payi_ms": float(np.deg2rad(pm[j]) / wc[j] * 1000),
            "min_return_diff": float(np.min(np.abs(1 + Lw)))}


OUT["paylar"] = {"PP": paylar(K_pp), "LQR": paylar(K_lqr)}

# ---------------------------------------------------------------------------
# 6) Gurultu: analitik yayilim + simulasyon + R taramasi
# ---------------------------------------------------------------------------
OUT["sigma"] = L(G.SIGMA, 6)
OUT["Ts"] = G.TS
OUT["noise_power"] = L(G.SIGMA**2 * G.TS, 12)
for ad, K in [("PP", K_pp), ("LQR", K_lqr)]:
    katki = np.abs(K) * G.SIGMA
    OUT.setdefault("sigma_u", {})[ad] = {"katki_mNm": L(katki * 1000, 3),
                                         "toplam_mNm": float(np.sqrt(np.sum(katki**2)) * 1000)}
th0 = np.deg2rad(10)
sonuc = {}
for ad, K in [("PP", K_pp), ("LQR", K_lqr)]:
    for gk in (0, 1):
        sonuc[(ad, gk)] = G.kosu(p, K, gk, [0, 0, th0, 0])
OUT["gurultu_tablo"] = {f"{ad}_{gk}": G.performans(r, th0) for (ad, gk), r in sonuc.items()}

# R taramasi + PP kutup olcekleme -> RMS theta vs RMS tork egrisi
tarama = {"LQR": [], "PP": []}
for Rv in [0.3, 1, 3, 10, 30, 100, 300, 1000, 3000]:
    K = lqr(A, B, Q, np.array([[Rv]])).ravel()
    m = G.performans(G.kosu(p, K, 1, [0, 0, 0, 0], t_son=8), 0)
    tarama["LQR"].append({"R": Rv, "rms_th": m["rms_theta_deg"], "rms_u": m["rms_tork_mNm"]})
from kontrol import kutup_yerlestir  # noqa: E402
for c in [0.5, 0.75, 1.0, 1.5, 2.0, 3.0]:
    K = kutup_yerlestir(A, B, KUTUPLAR * c).ravel()
    m = G.performans(G.kosu(p, K, 1, [0, 0, 0, 0], t_son=8), 0)
    tarama["PP"].append({"olcek": c, "rms_th": m["rms_theta_deg"], "rms_u": m["rms_tork_mNm"]})
OUT["tarama"] = tarama

# ---------------------------------------------------------------------------
# 7) Takip: referans-durum ve integral; bozucu analizi
# ---------------------------------------------------------------------------
Kt = T.kazanclar(p)
Aa, Ba = T.artirilmis(A, B)
OUT["Aa"], OUT["Ba"] = L(Aa, 4), L(Ba.ravel(), 4)
Ca = np.hstack([np.linalg.matrix_power(Aa, k) @ Ba for k in range(5)])
OUT["Ctrb_a_rank"] = int(np.linalg.matrix_rank(Ca))
Ros = np.block([[A, B], [-T.C_X, np.zeros((1, 1))]])
OUT["rosenbrock_det"] = float(np.linalg.det(Ros))
OUT["K_pp_i"], OUT["K_lqr_i"] = L(Kt["PP_I"], 5), L(Kt["LQR_I"], 5)
OUT["eig_pp_i"] = L(np.sort(np.linalg.eigvals(Aa - Ba @ Kt["PP_I"][None, :]).real), 3)
OUT["eig_lqr_i"] = [str(np.round(e, 3)) for e in np.sort_complex(np.linalg.eigvals(Aa - Ba @ Kt["LQR_I"][None, :]))]
OUT["Q_i"] = L(np.diag(T.Q_I), 2)
OUT["poles_i"] = L(T.KUTUPLAR_I, 2)
# bozucu girdi matrisi E (F -> [xdd, thdd])
Mk0 = np.array([[a11n, p["M"] * p["l"]], [p["M"] * p["l"], a22n]])
e2 = np.linalg.solve(Mk0, [1.0, p["l"]])
E = np.array([0, e2[0], 0, e2[1]])
OUT["E"] = L(E, 4)
F0 = 0.3
for ad in ("PP", "LQR"):
    K = Kt[ad]
    s_ss = -np.linalg.solve(A - B @ K[None, :], E * F0)
    OUT.setdefault("bozucu_analitik", {})[ad] = {"x_cm": float(s_ss[0] * 100),
                                                 "theta_deg": float(np.rad2deg(s_ss[2])),
                                                 "u_Nm": float(-(K @ s_ss))}
# simulasyonlar
tk = {}
for ad in ("PP", "LQR"):
    for gk in (0, 1):
        tk[("adim", ad, gk)] = T.kosu(p, Kt[ad], T.min_jerk, gk, t_son=8)
        tk[("adim_I", ad, gk)] = T.kosu(p, Kt[ad + "_I"], T.min_jerk, gk, t_son=8)
    tk[("basamak", ad)] = T.kosu(p, Kt[ad], T.basamak, 0, t_son=8)
    for gk in (0, 1):
        tk[("sinus", ad, gk)] = T.kosu(p, Kt[ad], T.sinus_basit(), gk, t_son=15)
        tk[("sinus_ff", ad, gk)] = T.kosu(p, Kt[ad], T.sinus_ff(p), gk, t_son=15)
    tk[("boz", ad)] = T.kosu(p, Kt[ad], T.sifir, 0, t_son=15, F=(1, 100, F0))
    tk[("boz_I", ad)] = T.kosu(p, Kt[ad + "_I"], T.sifir, 0, t_son=15, F=(1, 100, F0))
OUT["takip_tablo"] = {}
for ad in ("PP", "LQR"):
    for anahtar, ad2 in [("adim", "ref-state"), ("adim_I", "integral")]:
        for gk in (0, 1):
            OUT["takip_tablo"][f"{ad}_{ad2}_{gk}"] = T.takip_metrik(tk[(anahtar, ad, gk)])
    OUT["takip_tablo"][f"{ad}_basamak"] = T.takip_metrik(tk[("basamak", ad)])
    for anahtar in ("sinus", "sinus_ff"):
        for gk in (0, 1):
            rr = tk[(anahtar, ad, gk)]
            e = rr["s"][:, 0] - rr["x_ref"]
            m = rr["t"] >= 5
            OUT.setdefault("sinus", {})[f"{ad}_{anahtar}_{gk}"] = {
                "rms_hata_cm": float(np.sqrt(np.mean(e[m]**2)) * 100),
                "max_hata_cm": float(np.abs(e[m]).max() * 100),
                "max_tork_Nm": float(np.abs(rr["u"][m]).max())}
    for anahtar in ("boz", "boz_I"):
        rr = tk[(anahtar, ad)]
        OUT.setdefault("bozucu_sim", {})[f"{ad}_{anahtar}"] = {
            "x_son_cm": float(rr["s"][-1, 0] * 100),
            "theta_son_deg": float(np.rad2deg(rr["s"][-1, 2])),
            "x_max_cm": float(np.abs(rr["s"][:, 0]).max() * 100)}
OUT["sinus_Th_deg"] = float(np.rad2deg(T.sinus_ff(p).Th))
_M, _l, _r, _g, _a11, _a22 = T.ileri_besleme_katsayi(p)
OUT["ff_katsayi"] = {"a22+Mlr": _a22 + _M * _l * _r, "Mgl": _M * _g * _l, "Ml+a11r": _M * _l + _a11 * _r,
                     "a11r": _a11 * _r, "Mlr": _M * _l * _r}

# ---------------------------------------------------------------------------
# 8) Ayriklastirma (200 Hz) — sifir derece tutuculu
# ---------------------------------------------------------------------------
Ts = G.TS
Mx = expm(np.block([[A, B], [np.zeros((1, 5))]]) * Ts)
Ad, Bd = Mx[:4, :4], Mx[:4, 4:]
OUT["Ad"], OUT["Bd"] = L(Ad, 6), L(Bd.ravel(), 6)
for ad, K in [("PP", K_pp), ("LQR", K_lqr)]:
    OUT.setdefault("eig_ayrik", {})[ad] = float(np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K[None, :]))))

with open(os.path.join(KOK, "sayilar.json"), "w") as f:
    json.dump(OUT, f, indent=1, ensure_ascii=False)

# ===========================================================================
# SEKILLER
# ===========================================================================
# S1: robot semasi
fig, ax = plt.subplots(figsize=(5.2, 5.2))
ax.set_aspect("equal"); ax.axis("off")
R_ = 0.6; th_ = np.deg2rad(20); Lb = 3.0
ax.plot([-2.2, 3.2], [0, 0], "k", lw=2)
for xx in np.arange(-2.2, 3.2, 0.25):
    ax.plot([xx, xx - 0.15], [0, -0.15], "k", lw=0.8)
ax.add_patch(Circle((0, R_), R_, fc="0.85", ec="k", lw=1.5))
ax.plot(0, R_, "ko", ms=4)
top = (Lb * np.sin(th_), R_ + Lb * np.cos(th_))
ax.plot([0, top[0]], [R_, top[1]], color="tab:blue", lw=9, solid_capstyle="round", alpha=0.85)
cm = (Lb / 2 * np.sin(th_), R_ + Lb / 2 * np.cos(th_))
ax.plot(*cm, "o", mfc="yellow", mec="k", ms=11)
ax.text(cm[0] + 0.25, cm[1], r"$M,\ I_b$", fontsize=12)
ax.plot([0, 0], [R_, R_ + 3.3], "k--", lw=0.8)
ax.add_patch(Arc((0, R_), 2.6, 2.6, theta1=90 - np.rad2deg(th_), theta2=90, color="r", lw=1.5))
ax.text(0.2, R_ + 1.5, r"$\theta$", color="r", fontsize=14)
ax.annotate("", xy=(cm[0] - 0.12, cm[1] + 0.05), xytext=(0.0 - 0.12, R_ + 0.05),
            arrowprops=dict(arrowstyle="<->", color="0.3"))
ax.text(cm[0] / 2 - 0.55, (cm[1] + R_) / 2, r"$l$", fontsize=13)
ax.annotate("", xy=(R_, R_), xytext=(0, R_), arrowprops=dict(arrowstyle="->", color="0.3"))
ax.text(0.2, R_ - 0.3, r"$r$", fontsize=12)
ax.annotate("", xy=(1.3, -0.45), xytext=(0, -0.45), arrowprops=dict(arrowstyle="->", lw=1.5))
ax.plot([0, 0], [-0.3, -0.6], "k", lw=1)
ax.text(0.55, -0.8, r"$x$", fontsize=13)
ax.add_patch(FancyArrowPatch((-0.55, R_ + 0.55), (0.55, R_ + 0.55), connectionstyle="arc3,rad=-0.6",
                             arrowstyle="-|>", mutation_scale=14, color="darkred", lw=1.5))
ax.text(-0.95, R_ + 0.95, r"$\tau$", color="darkred", fontsize=14)
ax.annotate("", xy=cm, xytext=(cm[0] - 1.4, cm[1]),
            arrowprops=dict(arrowstyle="-|>", color="green", lw=2))
ax.text(cm[0] - 1.6, cm[1] + 0.2, r"$F$", color="green", fontsize=13)
ax.annotate("", xy=(cm[0], cm[1] - 1.0), xytext=cm,
            arrowprops=dict(arrowstyle="-|>", color="0.4", lw=1.5))
ax.text(cm[0] + 0.1, cm[1] - 0.9, r"$Mg$", fontsize=12)
ax.text(-1.75, R_ - 0.1, r"$m_w,\ I_w$", fontsize=11)
ax.set_xlim(-2.3, 3.3); ax.set_ylim(-1.1, 4.4)
kaydet(fig, "s01_sema.png")

# S2: blok diyagram (takip + gurultu)
fig, ax = plt.subplots(figsize=(10.5, 4.0))
ax.axis("off"); ax.set_xlim(0, 10.3); ax.set_ylim(-0.05, 3.75)


def kutu(xc, yc, w, h, yazi, fc="#e8f0fb"):
    ax.add_patch(FancyBboxPatch((xc - w / 2, yc - h / 2), w, h, boxstyle="round,pad=0.03",
                                fc=fc, ec="k"))
    ax.text(xc, yc, yazi, ha="center", va="center", fontsize=10)


def ok(a, b, yazi="", dy=0.12):
    ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", lw=1.2))
    if yazi:
        ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2 + dy, yazi, ha="center", fontsize=9)


def toplam(xc, yc):
    ax.add_patch(Circle((xc, yc), 0.16, fc="w", ec="k"))
    ax.text(xc, yc, r"$\Sigma$", ha="center", va="center", fontsize=9)


Y1, Y2, Y3 = 2.7, 1.45, 0.35          # ust (ana yol), orta (integral), alt (geri besleme)
kutu(0.85, Y1, 1.3, 0.7, "Reference\ngenerator")
toplam(2.3, Y1)
kutu(3.65, Y1, 0.7, 0.6, r"$K$")
toplam(4.6, Y1)
kutu(5.75, Y1, 1.0, 0.6, "Torque\nlimit", fc="#fbeee8")
kutu(7.45, Y1, 1.5, 0.8, "Nonlinear\nrobot\n" + r"$\dot s=f(s,\tau,F)$", fc="#eaf7e8")
toplam(8.9, Y3)
toplam(2.3, Y2 - 0.0)
kutu(3.15, Y2, 0.6, 0.5, r"$\int dt$", fc="#f4f4f4")
kutu(4.0, Y2, 0.5, 0.5, r"$k_i$", fc="#f4f4f4")
ok((1.5, Y1), (2.14, Y1), r"$s_{ref}$")
ok((2.46, Y1), (3.3, Y1), r"$s_{ref}-\hat s$", dy=0.15)
ok((4.0, Y1), (4.44, Y1))
ok((4.76, Y1), (5.25, Y1))
ok((6.25, Y1), (6.7, Y1), r"$\tau$")
ok((8.2, Y1), (9.7, Y1), r"$s$")
# ileri besleme u_ff: ref uretecinden ust hat
ax.plot([0.85, 0.85, 4.6], [Y1 + 0.35, 3.45, 3.45], "k", lw=1.2)
ok((4.6, 3.45), (4.6, Y1 + 0.16))
ax.text(2.6, 3.52, r"feedforward $u_{ff}$ (trajectory tracking)", fontsize=8.5)
# geri besleme: s -> +n -> s_hat
ax.plot([9.3, 9.3], [Y1, Y3], "k", lw=1.2)
ok((9.3, Y3), (9.06, Y3))
ok((9.9, 0.8), (8.98, Y3 + 0.14))
ax.text(9.35, 0.85, r"$n$ (sensor noise)", fontsize=9)
ax.plot([8.74, 2.3], [Y3, Y3], "k", lw=1.2)
ax.text(5.6, Y3 - 0.25, r"measured state $\hat s=s+n$", ha="center", fontsize=9)
ax.plot([2.3, 1.75, 1.75], [Y3, Y3, Y1 - 0.85], "k", lw=1.2)
ax.plot([1.75, 2.3], [Y1 - 0.85, Y1 - 0.85], "k", lw=1.2)
ok((2.3, Y1 - 0.85), (2.3, Y1 - 0.16))
ax.text(2.37, Y1 - 0.45, "−", fontsize=12)
ax.text(1.8, 0.75, r"$\hat s$", fontsize=10)
# integral dal: x_r - x_hat
ok((2.3, Y3), (2.3, Y2 - 0.16))
ax.text(2.37, Y2 - 0.45, r"$-\hat x$", fontsize=9)
ax.plot([1.2, 1.2, 2.14], [Y1 - 0.35, Y2, Y2], "k", lw=1.2)
ok((1.95, Y2), (2.14, Y2))
ax.text(1.25, Y2 + 0.08, r"$x_r$", fontsize=9)
ok((2.46, Y2), (2.85, Y2))
ok((3.45, Y2), (3.75, Y2))
ax.plot([4.25, 4.6], [Y2, Y2], "k", lw=1.2)
ok((4.6, Y2), (4.6, Y1 - 0.16))
ax.text(3.53, Y2 + 0.08, r"$\xi$", fontsize=10)
ax.text(4.68, Y2 + 0.3, r"$-k_i\,\xi$" + "\n(integral design only)", fontsize=8)
ax.annotate("", xy=(7.45, Y1 + 0.42), xytext=(7.45, 3.4), arrowprops=dict(arrowstyle="-|>", lw=1.2, color="green"))
ax.text(7.55, 3.3, r"$F$ (push / disturbance)", fontsize=9, color="green")
ax.text(4.0, Y1 + 0.42, r"$u=u_{ff}+K(s_{ref}-\hat s)-k_i\xi$", fontsize=9, color="navy")
kaydet(fig, "s02_blok.png")

# S3: kutup-sifir haritasi
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
ax[0].plot(np.real(np.linalg.eigvals(A)), np.imag(np.linalg.eigvals(A)), "kx", ms=10, mew=2, label="open loop")
ax[0].plot(OUT["eig_pp"], np.zeros(4), "o", color=RENK["PP"], mfc="none", ms=9, mew=2, label="pole placement")
el = np.linalg.eigvals(A - B @ K_lqr[None, :])
ax[0].plot(el.real, el.imag, "s", color=RENK["LQR"], mfc="none", ms=9, mew=2, label="LQR")
ax[0].axvline(0, color="k", lw=0.8); ax[0].set_xlim(-100, 20)
ax[0].set_xlabel("Re"); ax[0].set_ylabel("Im"); ax[0].legend(fontsize=8)
ax[0].set_title("Open- and closed-loop poles")
zz = OUT["tf"]["x"]["zeros"]
ax[1].plot(OUT["eig_A"], np.zeros(4), "kx", ms=10, mew=2, label="poles")
ax[1].plot(zz, np.zeros(len(zz)), "o", color="purple", mfc="none", ms=10, mew=2, label=r"zeros of $X(s)/T(s)$")
ax[1].axvline(0, color="k", lw=0.8); ax[1].legend(fontsize=8)
ax[1].set_xlabel("Re"); ax[1].set_title(r"Open loop $G_{x\tau}(s)$: right-half-plane zero")
ax[1].set_xlim(-20, 20)
kaydet(fig, "s03_kutup_sifir.png")

# S4: regulasyon 10 derece, gurultusuz
fig, ax = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True)
for ad in ("PP", "LQR"):
    r_ = sonuc[(ad, 0)]
    ax[0].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), color=RENK[ad], lw=2, label=AD[ad])
    ax[1].plot(r_["t"], 100 * r_["s"][:, 0], color=RENK[ad], lw=2)
    ax[2].plot(r_["t"], r_["u"], color=RENK[ad], lw=2)
ax[0].set_ylabel(r"$\theta$ [deg]"); ax[0].legend()
ax[1].set_ylabel("x [cm]"); ax[2].set_ylabel(r"$\tau$ [N m]"); ax[2].set_xlabel("Time [s]")
ax[0].set_title(r"Regulation from $\theta_0=10^\circ$ (noise-free, nonlinear model)")
for a in ax:
    a.set_xlim(0, 5)
kaydet(fig, "s04_regulasyon.png")

# S5: gurultu yakin plan
fig, ax = plt.subplots(2, 2, figsize=(10, 5.5), sharex=True)
for j, ad in enumerate(("PP", "LQR")):
    for gk, lw, al, lab in [(1, 0.8, 0.6, "noisy"), (0, 2, 1, "noise-free")]:
        r_ = sonuc[(ad, gk)]
        mm = r_["t"] >= 3
        ax[0, j].plot(r_["t"][mm], np.rad2deg(r_["s"][mm, 2]), color=RENK[ad], lw=lw, alpha=al, label=lab)
        ax[1, j].plot(r_["t"][mm], 1000 * r_["u"][mm], color=RENK[ad], lw=lw, alpha=al)
    ax[0, j].set_title(AD[ad]); ax[0, j].legend(fontsize=8)
    ax[1, j].set_xlabel("Time [s]")
ax[0, 0].set_ylabel(r"$\theta$ [deg]"); ax[1, 0].set_ylabel(r"$\tau$ [mN m]")
for i in range(2):
    lo = min(ax[i, 0].get_ylim()[0], ax[i, 1].get_ylim()[0])
    hi = max(ax[i, 0].get_ylim()[1], ax[i, 1].get_ylim()[1])
    ax[i, 0].set_ylim(lo, hi); ax[i, 1].set_ylim(lo, hi)
fig.suptitle(r"Effect of sensor noise after recovery ($t\geq 3$ s), identical noise realisation")
kaydet(fig, "s05_gurultu.png")

# S6: olculen vs gercek aci
r_ = sonuc[("LQR", 1)]
fig, ax = plt.subplots(figsize=(9, 3.2))
ax.plot(r_["t"], np.rad2deg(r_["olcum"][:, 2]), color="0.6", lw=0.7, label=r"measured $\hat\theta$")
ax.plot(r_["t"], np.rad2deg(r_["s"][:, 2]), color=RENK["LQR"], lw=2, label=r"true $\theta$ (LQR)")
ax.set_xlabel("Time [s]"); ax.set_ylabel(r"$\theta$ [deg]"); ax.legend(); ax.set_ylim(-3, 10.5)
kaydet(fig, "s06_olcum.png")

# S7: odunlesim egrisi
fig, ax = plt.subplots(figsize=(7, 4.5))
xs = [d["rms_u"] for d in tarama["LQR"]]; ys = [d["rms_th"] for d in tarama["LQR"]]
ax.plot(xs, ys, "s-", color=RENK["LQR"], label="LQR, R swept")
for d in tarama["LQR"]:
    ax.annotate(f"R={d['R']:g}", (d["rms_u"], d["rms_th"]), textcoords="offset points", xytext=(5, 4), fontsize=7)
xs = [d["rms_u"] for d in tarama["PP"]]; ys = [d["rms_th"] for d in tarama["PP"]]
ax.plot(xs, ys, "o-", color=RENK["PP"], label=r"Pole placement, poles $\times c$")
for d in tarama["PP"]:
    ax.annotate(f"c={d['olcek']:g}", (d["rms_u"], d["rms_th"]), textcoords="offset points", xytext=(5, -9), fontsize=7)
ax.set_xscale("log"); ax.set_yscale("log")
ax.set_xlabel(r"RMS torque [mN m]  (actuator activity)"); ax.set_ylabel(r"RMS $\theta$ [deg]  (balance quality)")
ax.set_title("Noise trade-off: upright robot, sensor noise only, 8 s")
ax.legend()
kaydet(fig, "s07_odunlesim.png")

# S8: takip (yumusak referans, referans-durum), gurultusuz+gurultulu
fig, ax = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True)
r0 = tk[("adim", "PP", 0)]
ax[0].plot(r0["t"], 100 * r0["x_ref"], "k--", lw=1.2, label=r"$x_r$ (minimum-jerk)")
for ad in ("PP", "LQR"):
    for gk, lw, al in [(1, 0.8, 0.5), (0, 2, 1)]:
        r_ = tk[("adim", ad, gk)]
        lab = f"{AD[ad]} ({'noisy' if gk else 'noise-free'})"
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], color=RENK[ad], lw=lw, alpha=al, label=lab)
        ax[1].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), color=RENK[ad], lw=lw, alpha=al)
        ax[2].plot(r_["t"], r_["u"], color=RENK[ad], lw=lw, alpha=al)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=8)
ax[1].set_ylabel(r"$\theta$ [deg]"); ax[2].set_ylabel(r"$\tau$ [N m]"); ax[2].set_xlabel("Time [s]")
ax[0].set_title(r"Point-to-point tracking, 0 → 30 cm in 1.5 s, $s_{ref}=[x_r,0,0,0]^T$")
kaydet(fig, "s08_takip.png")

# S9: basamak referans: ters hareket belirgin
fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
for ad in ("PP", "LQR"):
    r_ = tk[("basamak", ad)]
    ax[0].plot(r_["t"], 100 * r_["s"][:, 0], color=RENK[ad], lw=2, label=AD[ad])
    ax[1].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), color=RENK[ad], lw=2)
ax[0].plot(r_["t"], 100 * r_["x_ref"], "k--", lw=1, label=r"$x_r$ (step)")
ax[0].set_ylabel("x [cm]"); ax[0].legend(); ax[1].set_ylabel(r"$\theta$ [deg]")
ax[1].set_xlabel("Time [s]"); ax[0].set_title("Step reference: non-minimum-phase undershoot")
for a in ax:
    a.set_xlim(0.5, 6)
kaydet(fig, "s09_basamak.png")

# S10: sinus takibi: ileri beslemesiz vs model tabanli ileri besleme (gurultulu)
fig, ax = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
r0 = tk[("sinus", "PP", 0)]
ax[0].plot(r0["t"], 100 * r0["x_ref"], "k--", lw=1.2, label=r"$x_r$")
for ad in ("PP", "LQR"):
    for anahtar, ls, lab in [("sinus", ":", "no feedforward"), ("sinus_ff", "-", "model-based feedforward")]:
        r_ = tk[(anahtar, ad, 1)]
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], ls, color=RENK[ad], lw=1.5, label=f"{AD[ad]}, {lab}")
        ax[1].plot(r_["t"], 100 * (r_["s"][:, 0] - r_["x_ref"]), ls, color=RENK[ad], lw=1.2)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=7, ncol=2, loc="lower left")
ax[1].set_ylabel(r"$x-x_r$ [cm]"); ax[1].set_xlabel("Time [s]")
ax[0].set_title(r"Sinusoidal trajectory $x_r=0.15\sin(2\pi\,0.2\,t)$ m (with sensor noise)")
kaydet(fig, "s10_sinus.png")

# S11: bozucu: integralsiz vs integralli
fig, ax = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
for ad in ("PP", "LQR"):
    for anahtar, ls, lab in [("boz", "--", "reference-state"), ("boz_I", "-", "with integral action")]:
        r_ = tk[(anahtar, ad)]
        ax[0].plot(r_["t"], 100 * r_["s"][:, 0], ls, color=RENK[ad], lw=1.8, label=f"{AD[ad]}, {lab}")
        ax[1].plot(r_["t"], np.rad2deg(r_["s"][:, 2]), ls, color=RENK[ad], lw=1.5)
ax[0].set_ylabel("x [cm]"); ax[0].legend(fontsize=8)
ax[1].set_ylabel(r"$\theta$ [deg]"); ax[1].set_xlabel("Time [s]")
ax[0].set_title(r"Constant disturbance $F=0.3$ N from $t=1$ s, $x_r=0$")
kaydet(fig, "s11_bozucu.png")

# S12: integral tasarimin basamak takibi (asim)
fig, ax = plt.subplots(figsize=(8, 3.5))
r0 = tk[("adim", "PP", 0)]
ax.plot(r0["t"], 100 * r0["x_ref"], "k--", lw=1.2, label=r"$x_r$")
for ad in ("PP", "LQR"):
    ax.plot(tk[("adim", ad, 0)]["t"], 100 * tk[("adim", ad, 0)]["s"][:, 0], ":", color=RENK[ad], lw=1.8, label=f"{AD[ad]}, reference-state")
    ax.plot(tk[("adim_I", ad, 0)]["t"], 100 * tk[("adim_I", ad, 0)]["s"][:, 0], "-", color=RENK[ad], lw=2, label=f"{AD[ad]}, integral")
ax.set_xlabel("Time [s]"); ax.set_ylabel("x [cm]"); ax.legend(fontsize=8)
ax.set_title("Price of integral action: overshoot in reference tracking")
kaydet(fig, "s12_integral_asim.png")

print(json.dumps({k: OUT[k] for k in ("lagrange_dogru", "K_pp", "K_ack", "K_lqr", "paylar",
                                      "nmp_zero", "bozucu_analitik", "bozucu_sim")}, indent=1))
