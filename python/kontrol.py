"""Kontrolculer (PID, kutup yerlestirme, LQR) ve dogrusal olmayan simulasyon."""
import json

import numpy as np
from scipy.linalg import solve_continuous_are
from scipy.signal import place_poles

from robot import dinamik, dogrusallastir, parametreler

# LQR agirliklari: theta'yi (100) konumdan (10) daha cok cezalandir -> once dik
# dur, sonra yavasca yerine don. Hizlara kucuk agirlik (1).
# R = tork maliyeti. R=1 secilince bir kapali cevrim kutbu -916 rad/s'ye gidiyor:
# 500 Hz kontrol dongusu ve gercek motor bunu takip edemez, tork titrer.
# R=100 -> en hizli kutup -94 rad/s, tork siniri asilmiyor, toparlanma ayni.
Q_VARSAYILAN = np.diag([10.0, 1.0, 100.0, 1.0])
R_VARSAYILAN = np.array([[100.0]])
# Kutup yerlestirme: hizli ciftler (-8,-9) aciyi, yavas ciftler (-2,-3) konumu
# toparlar. Acik cevrim kararsiz kok +15.4 oldugu icin tork siniri icinde kalan
# makul hizlar secildi.
KUTUPLAR = np.array([-2.0, -3.0, -8.0, -9.0])
# Sadece aci icin PID: dogrusal modelde theta alt sistemi
#   thdd = 235.9*th - 908.9*tau  ->  tau = kp*th + kd*thd + ki*int(th)
# kp, kd: wn = 10 rad/s, zeta = 0.8 icin (908.9*kp - 235.9 = 100, 908.9*kd = 16)
PID_KAZANC = dict(kp=0.37, ki=0.5, kd=0.0176)


def lqr(A, B, Q, R):
    """u = -K s; K = R^-1 B^T P, P: surekli Riccati cozumu."""
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def kutup_yerlestir(A, B, kutuplar):
    return place_poles(A, B, kutuplar).gain_matrix


def durum_geri_besleme(K):
    K = np.asarray(K).reshape(1, 4)
    return lambda t, s: float(-(K @ s)[0])


class PID:
    """Ayrik PID, clamping anti-windup: cikis doyumdayken integral buyumez ve
    |integral| <= tau_max/ki ile sinirlanir."""

    def __init__(self, kp, ki, kd, dt, tau_max):
        self.kp, self.ki, self.kd, self.dt, self.tau_max = kp, ki, kd, dt, tau_max
        self.integral = 0.0

    def adim(self, hata, hata_turevi):
        aday = self.integral + hata * self.dt
        u = self.kp * hata + self.ki * aday + self.kd * hata_turevi
        if abs(u) < self.tau_max:          # doyumda degilse integrali kabul et
            self.integral = aday
        if self.ki > 0:
            sinir = self.tau_max / self.ki
            self.integral = float(np.clip(self.integral, -sinir, sinir))
        u = self.kp * hata + self.ki * self.integral + self.kd * hata_turevi
        return float(np.clip(u, -self.tau_max, self.tau_max))


def pid_kontrolcu(p, dt=0.002, **kazanc):
    """Sadece theta'ya bakan PID; x ve xdot'u gormez (bu yuzden robot kayar)."""
    k = {**PID_KAZANC, **kazanc}
    pid = PID(k["kp"], k["ki"], k["kd"], dt, p["tau_max"])
    return lambda t, s: pid.adim(s[2], s[3])


def simule(p, kontrolcu, s0, t_son, dt=0.002, itme=None):
    """Sabit adimli RK4. Her adimda u = kontrolcu(t, s) hesaplanir, tork
    sinirina kirpilir ve adim boyunca sabit tutulur (sifirinci derece tutucu).
    itme = (t0, sure, F_N): govdeye yatay kuvvet. |theta| > 90 deg -> dustu."""
    n = int(round(t_son / dt)) + 1
    t = np.arange(n) * dt
    S = np.zeros((n, 4))
    U = np.zeros(n)
    S[0] = s0
    dustu = False
    son = n
    for k in range(n - 1):
        s = S[k]
        u = float(np.clip(kontrolcu(t[k], s), -p["tau_max"], p["tau_max"]))
        U[k] = u
        F = itme[2] if itme and itme[0] <= t[k] < itme[0] + itme[1] else 0.0
        f = lambda x: dinamik(x, u, p, F)  # noqa: E731
        k1 = f(s)
        k2 = f(s + dt / 2 * k1)
        k3 = f(s + dt / 2 * k2)
        k4 = f(s + dt * k3)
        S[k + 1] = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if abs(S[k + 1, 2]) > np.pi / 2:
            dustu, son = True, k + 2
            break
    U[son - 1] = U[son - 2] if son > 1 else 0.0
    return dict(t=t[:son], s=S[:son], u=U[:son], dustu=dustu)


def referans_yaz(yol):
    """MATLAB testlerinin karsilastirdigi referans degerler."""
    p = parametreler()
    A, B = dogrusallastir(p)
    d = dict(
        p=p, A=A.tolist(), B=B.tolist(),
        Q=Q_VARSAYILAN.tolist(), R=R_VARSAYILAN.tolist(),
        kutuplar=KUTUPLAR.tolist(), pid=PID_KAZANC,
        K_lqr=lqr(A, B, Q_VARSAYILAN, R_VARSAYILAN).tolist(),
        K_place=kutup_yerlestir(A, B, KUTUPLAR).tolist(),
        eig_A=sorted(np.real(np.linalg.eigvals(A)).tolist()),
    )
    # Simulink karsilastirmasi icin: LQR, 10 derece baslangic, 0.01 s ornekli
    r = simule(p, durum_geri_besleme(d["K_lqr"]), [0, 0, np.deg2rad(10), 0], 5.0)
    d["lqr_10_derece"] = dict(t=r["t"][::5].tolist(), theta=r["s"][::5, 2].tolist())
    with open(yol, "w") as f:
        json.dump(d, f, indent=2)
    return d


if __name__ == "__main__":
    import os
    d = referans_yaz(os.path.join(os.path.dirname(__file__), "referans.json"))
    np.set_printoptions(precision=4, suppress=True)
    print("K_lqr  =", np.array(d["K_lqr"]))
    print("K_place=", np.array(d["K_place"]))
