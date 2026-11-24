"""Iki tekerlekli dengeleyici robot: dogrusal olmayan model ve dogrusallastirma.

Durum vektoru s = [x, xdot, theta, thetadot]
  x      : tekerlek merkezinin yatay konumu [m]
  theta  : govdenin dikeyle acisi [rad], 0 = dik, >0 = ileri (+x) egik
Giris   tau : iki motorun toplam torku [N*m]; tekerlege +tau, govdeye -tau

Lagrange ile elde edilen hareket denklemleri (genellestirilmis kuvvetler
Q_x = tau/r, Q_theta = -tau):
  (1) a11*xdd + M*l*cos(th)*thdd - M*l*sin(th)*thd^2 = tau/r
  (2) M*l*cos(th)*xdd + a22*thdd - M*g*l*sin(th)   = -tau
  a11 = M + mw + Iw/r^2 ,  a22 = Ib + M*l^2
"""
import numpy as np


def parametreler():
    """Ornek hobi robotu parametreleri (gercek robot olculunce guncellenir)."""
    M, l, m, r = 1.0, 0.10, 0.03, 0.033
    return dict(
        M=M,                 # govde kutlesi [kg]
        l=l,                 # aks -> agirlik merkezi mesafesi [m]
        Ib=M * l**2 / 3,     # govde ataleti (agirlik merkezi etrafinda) [kg m^2]
        m=m,                 # tek tekerlek kutlesi [kg]
        mw=2 * m,            # iki tekerlek toplam kutlesi
        r=r,                 # tekerlek yaricapi [m]
        Iw=2 * (m * r**2 / 2),  # iki tekerlegin toplam ataleti (dolu disk)
        g=9.81,
        tau_max=0.5,         # iki motorun toplam tork siniri [N m]
    )


def _katsayilar(p):
    a11 = p["M"] + p["mw"] + p["Iw"] / p["r"] ** 2
    a22 = p["Ib"] + p["M"] * p["l"] ** 2
    return a11, a22


def dinamik(s, tau, p, F=0.0):
    """sdot = f(s, tau). F: govdeye agirlik merkezinden uygulanan yatay itme [N]
    (Q_x += F, Q_theta += F*l*cos(theta))."""
    _, xd, th, thd = s
    M, l, g, r = p["M"], p["l"], p["g"], p["r"]
    a11, a22 = _katsayilar(p)
    c, sn = np.cos(th), np.sin(th)
    kutle = np.array([[a11, M * l * c],
                      [M * l * c, a22]])
    sag = np.array([tau / r + M * l * sn * thd**2 + F,
                    M * g * l * sn - tau + F * l * c])
    xdd, thdd = np.linalg.solve(kutle, sag)
    return np.array([xd, xdd, thd, thdd])


def dogrusallastir(p, s0=np.zeros(4)):
    """Denge noktasi s0 (theta0 = 0 veya pi, hizlar sifir) etrafinda analitik
    dogrusallastirma: sin(th0+d) ~ sin th0 + cos th0*d, thd^2 ~ 0.
    Denklemler: a11*xdd + c0*M*l*thdd = tau/r
                c0*M*l*xdd + a22*thdd - c0*M*g*l*d = -tau   (c0 = cos th0)"""
    M, l, g, r = p["M"], p["l"], p["g"], p["r"]
    a11, a22 = _katsayilar(p)
    c0 = np.cos(s0[2])
    D = a11 * a22 - (c0 * M * l) ** 2          # kutle matrisinin determinanti
    # [xdd, thdd] = inv(kutle) @ [tau/r, c0*M*g*l*d - tau]
    A = np.zeros((4, 4))
    A[0, 1] = 1.0
    A[2, 3] = 1.0
    A[1, 2] = -(c0 * M * l) * (c0 * M * g * l) / D
    A[3, 2] = a11 * (c0 * M * g * l) / D
    B = np.zeros((4, 1))
    B[1, 0] = (a22 / r + c0 * M * l) / D
    B[3, 0] = (-c0 * M * l / r - a11) / D
    return A, B


def sayisal_jacobian(p, s0=np.zeros(4), eps=1e-6):
    """Merkezi fark ile A = df/ds, B = df/dtau (analitik sonucu kontrol icin)."""
    s0 = np.asarray(s0, dtype=float)
    A = np.zeros((4, 4))
    for i in range(4):
        e = np.zeros(4)
        e[i] = eps
        A[:, i] = (dinamik(s0 + e, 0.0, p) - dinamik(s0 - e, 0.0, p)) / (2 * eps)
    B = ((dinamik(s0, eps, p) - dinamik(s0, -eps, p)) / (2 * eps)).reshape(4, 1)
    return A, B


def kontrol_edilebilir_mi(A, B):
    n = A.shape[0]
    C = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(n)])
    return np.linalg.matrix_rank(C) == n
