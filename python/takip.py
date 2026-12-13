"""Takip (tracking) kontrolu: robotu dengede tutarken x_ref konumuna gotur.

Iki tasarim:
 1) Referans-durum geri beslemesi:  u = u_ff - K (s - s_ref)
    Noktadan noktaya: s_ref = [x_r, 0, 0, 0], u_ff = 0 (x'te saf integrator
    oldugu icin kalici hata 0). Periyodik yorunge: s_ref ve u_ff modelden
    (ters dinamik) hesaplanir -> tam takip.
 2) Integral etkili (servo):  xi_dot = x_r - x,  u = -K (s - s_ref) - k_i * xi
    Sabit bozucu kuvvette (egim, ruzgar) bile kalici hata 0; bedeli asim.
Gurultu, gurultu.py ile ayni (kontrolcu olculen durumu gorur).
"""
import numpy as np

from gurultu import SIGMA, TS
from kontrol import KUTUPLAR, Q_VARSAYILAN, R_VARSAYILAN, kutup_yerlestir, lqr, simule
from robot import dogrusallastir

C_X = np.array([[1.0, 0.0, 0.0, 0.0]])
KUTUPLAR_I = np.array([-2.0, -2.5, -3.0, -8.0, -9.0])   # 5. kutup: integrator
Q_I = np.diag([10.0, 1.0, 100.0, 1.0, 5.0])            # 5. agirlik: integral


def artirilmis(A, B):
    """z = [s; xi],  zdot = Aa z + Ba u + [0; 1] x_r"""
    Aa = np.block([[A, np.zeros((4, 1))], [-C_X, np.zeros((1, 1))]])
    Ba = np.vstack([B, [[0.0]]])
    return Aa, Ba


def kazanclar(p):
    A, B = dogrusallastir(p)
    Aa, Ba = artirilmis(A, B)
    return {
        "PP": kutup_yerlestir(A, B, KUTUPLAR).ravel(),
        "LQR": lqr(A, B, Q_VARSAYILAN, R_VARSAYILAN).ravel(),
        "PP_I": kutup_yerlestir(Aa, Ba, KUTUPLAR_I).ravel(),
        "LQR_I": lqr(Aa, Ba, Q_I, R_VARSAYILAN).ravel(),
    }


def min_jerk(t, t0=1.0, X=0.3, T=1.5):
    """Noktadan noktaya: 0 -> X, T saniyede, 5. derece polinom.
    Sadece konum referansi: s_ref = [x_r, 0, 0, 0], u_ff = 0."""
    if t < t0:
        return np.zeros(4), 0.0
    s = min((t - t0) / T, 1.0)
    return np.array([X * (10 * s**3 - 15 * s**4 + 6 * s**5), 0, 0, 0]), 0.0


def basamak(t, t0=1.0, X=0.3):
    return np.array([X if t >= t0 else 0.0, 0, 0, 0]), 0.0


def sifir(t):
    return np.zeros(4), 0.0


def ileri_besleme_katsayi(p):
    """Dogrusal denklemlerden tau elenir:
       (a22 + M l r) thdd - M g l th = -(M l + a11 r) xdd
       tau = a11 r xdd + M l r thdd
    Sinus x_r = X sin(wt) icin kalici cozum th_r = Th sin(wt):
       Th = -(M l + a11 r) w^2 X / ((a22 + M l r) w^2 + M g l)"""
    M, l, r, g = p["M"], p["l"], p["r"], p["g"]
    a11 = M + p["mw"] + p["Iw"] / r**2
    a22 = p["Ib"] + M * l**2
    return M, l, r, g, a11, a22


def sinus_ff(p, X=0.15, f=0.2):
    """Tam (model tabanli) ileri beslemeli sinus referansi."""
    M, l, r, g, a11, a22 = ileri_besleme_katsayi(p)
    w = 2 * np.pi * f
    Th = -(M * l + a11 * r) * w**2 * X / ((a22 + M * l * r) * w**2 + M * g * l)

    def ref(t):
        sn, cs = np.sin(w * t), np.cos(w * t)
        s_ref = np.array([X * sn, X * w * cs, Th * sn, Th * w * cs])
        u_ff = a11 * r * (-X * w**2 * sn) + M * l * r * (-Th * w**2 * sn)
        return s_ref, u_ff
    ref.Th = Th
    return ref


def sinus_basit(X=0.15, f=0.2):
    """Ileri beslemesiz: s_ref = [x_r, xdot_r, 0, 0], u_ff = 0."""
    w = 2 * np.pi * f

    def ref(t):
        return np.array([X * np.sin(w * t), X * w * np.cos(w * t), 0, 0]), 0.0
    return ref


def takip_kontrolcu(K, ref, gurultu_ac=0, tohum=1):
    """K: 4 (integralsiz) veya 5 (son eleman k_i) elemanli kazanc.
    ref(t) -> (s_ref, u_ff);  u = u_ff - K (s_olculen - s_ref) [- k_i xi]"""
    K = np.asarray(K, dtype=float).ravel()
    integral = K.size == 5
    rng = np.random.default_rng(tohum)
    st = {"xi": 0.0, "t": 0.0, "k": -1, "n": np.zeros(4)}

    def kc(t, s):
        k = int(np.floor(t / TS + 1e-9))
        while st["k"] < k:
            st["n"] = gurultu_ac * SIGMA * rng.standard_normal(4)
            st["k"] += 1
        olc = s + st["n"]
        s_ref, u_ff = ref(t)
        xr = s_ref[0]
        e = olc - s_ref
        u = u_ff - K[:4] @ e
        if integral:
            st["xi"] += (xr - olc[0]) * (t - st["t"])
            u -= K[4] * st["xi"]
        st["t"] = t
        return float(u)

    kc.st = st
    return kc


def kosu(p, K, ref, gurultu_ac=0, t_son=8.0, F=None, s0=(0, 0, 0, 0)):
    kc = takip_kontrolcu(K, ref, gurultu_ac)
    r = simule(p, kc, list(s0), t_son, dt=0.001, itme=F)
    r["s_ref"] = np.array([ref(t)[0] for t in r["t"]])
    r["x_ref"] = r["s_ref"][:, 0]
    return r


def takip_metrik(r, X=0.3, t0=1.0, bant=0.02):
    """Basamak/yumusak referans icin metrikler (bant: X'in %2'si)."""
    t, x, th, u = r["t"], r["s"][:, 0], r["s"][:, 2], r["u"]
    disari = np.where(np.abs(x - X) > bant * X)[0]
    return {
        "ters_hareket_cm": float(max(0.0, -x[t >= t0].min()) * 100),
        "asim_cm": float(max(0.0, x.max() - X) * 100),
        "oturma_s": float(t[disari[-1]] - t0) if len(disari) else 0.0,
        "max_theta_deg": float(np.rad2deg(np.abs(th).max())),
        "max_tork_Nm": float(np.abs(u).max()),
        "son_hata_mm": float(abs(x[-1] - X) * 1000),
    }
