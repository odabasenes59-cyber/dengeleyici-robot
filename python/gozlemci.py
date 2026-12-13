"""Tam dereceli gozlemci (full-order observer) ile durum geri beslemesi.

Olculen:  y = C s + n,  C satirlari: x (enkoder), theta (IMU ivmeolcer),
          thdot (IMU jiroskop).  Olculmeyen: xdot (enkoder turevi gurultulu).
Gozlemci: sh_dot = A sh + B u + L (y - C sh)
Kontrol:  u = u_ff - K (sh - s_ref) [- k_i xi],  xi_dot = x_r - y_x

L elle (blok kosegen) secilir, boylece hata dinamigi A - LC iki 2x2 bloga
ayrilir:
  x blogu     [[-l1, 1], [-l2, 0]]          -> s^2 + l1 s + l2 = (s+p1)(s+p2)
  theta blogu [[-lam, 1], [0, -lam]]        -> (s+lam)^2
  L[1,1] = a23 ve L[3,1] = a43, A'daki theta baglantilarini sifirlar.
"""
import numpy as np

from gurultu import SIGMA, TS
from kontrol import simule
from robot import dogrusallastir

C_Y = np.array([[1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0]])
SIGMA_Y = SIGMA[[0, 2, 3]]
GOZ_X = (50.0, 55.0)     # x blogu kutuplari  -> -50, -55
GOZ_LAM = 80.0           # theta blogu cift kutup -> -80, -80


def gozlemci_kazanc(A, p1=GOZ_X[0], p2=GOZ_X[1], lam=GOZ_LAM):
    a23, a43 = A[1, 2], A[3, 2]
    return np.array([[p1 + p2, 0.0, 0.0],
                     [p1 * p2, a23, 0.0],
                     [0.0, lam, 0.0],
                     [0.0, a43, lam]])


def gozlemcili_kontrolcu(p, K, L, ref=None, gurultu_ac=0, tohum=1, dt=0.001):
    """Gozlemci her dt'de (Euler) guncellenir; olcum TS boyunca sabit."""
    A, B = dogrusallastir(p)
    B = B.ravel()
    K = np.asarray(K, dtype=float).ravel()
    integral = K.size == 5
    rng = np.random.default_rng(tohum)
    st = {"k": -1, "n": np.zeros(3), "sh": None, "xi": 0.0, "kayit": []}

    def kc(t, s):
        k = int(np.floor(t / TS + 1e-9))
        while st["k"] < k:
            st["n"] = gurultu_ac * SIGMA_Y * rng.standard_normal(3)
            st["k"] += 1
        y = C_Y @ s + st["n"]
        if st["sh"] is None:                     # ilk olcumle baslat
            st["sh"] = np.array([y[0], 0.0, y[1], y[2]])
        s_ref, u_ff = ref(t) if ref else (np.zeros(4), 0.0)
        u = u_ff - K[:4] @ (st["sh"] - s_ref)
        if integral:
            u -= K[4] * st["xi"]
            st["xi"] += dt * (s_ref[0] - y[0])
        u = float(np.clip(u, -p["tau_max"], p["tau_max"]))
        st["kayit"].append(st["sh"].copy())
        sh = st["sh"]
        st["sh"] = sh + dt * (A @ sh + B * u + L @ (y - C_Y @ sh))
        return u

    kc.st = st
    return kc


def kosu(p, K, L, gurultu_ac=0, s0=(0, 0, 0, 0), t_son=8.0, ref=None, F=None,
         tohum=1):
    kc = gozlemcili_kontrolcu(p, K, L, ref, gurultu_ac, tohum)
    r = simule(p, kc, list(s0), t_son, dt=0.001, itme=F)
    sh = np.array(kc.st["kayit"])
    r["sh"] = np.vstack([sh, sh[-1:]])[: len(r["t"])]
    if ref:
        r["s_ref"] = np.array([ref(t)[0] for t in r["t"]])
        r["x_ref"] = r["s_ref"][:, 0]
    return r


def kontrolcu_tf_dongu(A, B, K, L, w):
    """Tesis girisinden kirilan dongu L(jw) = Kc(jw) G(jw),
    Kc = K (sI - A + BK + LC)^-1 L  (y -> -u),  G = C (sI - A)^-1 B."""
    K = np.asarray(K, dtype=float).reshape(1, 4)
    I4 = np.eye(4)
    Ak = A - B @ K - L @ C_Y
    out = []
    for x in w:
        G = C_Y @ np.linalg.solve(1j * x * I4 - A, B)
        Kc = K @ np.linalg.solve(1j * x * I4 - Ak, L)
        out.append((Kc @ G)[0, 0])
    return np.array(out)


def paylar(A, B, K, L):
    w = np.logspace(-2, 4, 40000)
    Lw = kontrolcu_tf_dongu(A, B, K, L, w)
    i = np.where(np.diff(np.sign(np.abs(Lw) - 1)))[0][-1]
    pm = float(((np.degrees(np.angle(Lw[i])) + 360) % 360) - 180)
    K = np.asarray(K, dtype=float).reshape(1, 4)
    ok = [a for a in np.linspace(0.01, 20, 2000)
          if np.all(np.linalg.eigvals(np.block([[A, -a * B @ K],
                                                [L @ C_Y, A - B @ K - L @ C_Y]])).real < 0)]
    return {"wc": float(w[i]), "pm_deg": pm, "gecikme_ms": float(np.radians(pm) / w[i] * 1000),
            "alfa_min": float(min(ok)), "min_1L": float(np.min(np.abs(1 + Lw)))}
