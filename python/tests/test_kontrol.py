"""Task 2 testleri: kontrolculer ve dogrusal olmayan kapali cevrim."""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from kontrol import (PID, KUTUPLAR, Q_VARSAYILAN, R_VARSAYILAN,  # noqa: E402
                     kutup_yerlestir, lqr, pid_kontrolcu, referans_yaz,
                     simule, durum_geri_besleme)
from robot import dogrusallastir, parametreler  # noqa: E402

p = parametreler()
A, B = dogrusallastir(p)
D10 = np.deg2rad(10)


def _lqr_kontrolcu(R=R_VARSAYILAN):
    return durum_geri_besleme(lqr(A, B, Q_VARSAYILAN, R))


def test_lqr_kapali_cevrim_kararli():
    K = lqr(A, B, Q_VARSAYILAN, R_VARSAYILAN)
    assert K.shape == (1, 4)
    assert np.max(np.real(np.linalg.eigvals(A - B @ K))) < 0


def test_lqr_10_derece_toparlar():
    r = simule(p, _lqr_kontrolcu(), [0, 0, D10, 0], 5.0)
    assert not r["dustu"]
    sonra = r["t"] >= 2.0
    assert np.max(np.abs(r["s"][sonra, 2])) < np.deg2rad(0.5)
    assert abs(r["s"][-1, 0]) < 0.05


def test_place_kutuplar_dogru():
    K = kutup_yerlestir(A, B, KUTUPLAR)
    assert np.allclose(np.sort(np.real(np.linalg.eigvals(A - B @ K))),
                       np.sort(KUTUPLAR), atol=1e-6)


def test_pd_dik_durur_ama_kayar():
    # Sadece aciya PD (ki=0): dik durur ama sabit hizla kaymaya devam eder
    r = simule(p, pid_kontrolcu(p, ki=0.0), [0, 0, D10, 0], 5.0)
    assert not r["dustu"]
    assert abs(r["s"][-1, 2]) < np.deg2rad(1)
    assert abs(r["s"][-1, 1]) > 0.05


def test_pid_durur_ama_yerine_donmez():
    # Integral eklenince robot durur ama konumu kontrol edilmedigi icin
    # baslangic noktasina donmez (LQR'in 0.05 m olcutunu gecemez)
    r = simule(p, pid_kontrolcu(p), [0, 0, D10, 0], 5.0)
    assert not r["dustu"]
    assert abs(r["s"][-1, 2]) < np.deg2rad(1)
    assert abs(r["s"][-1, 0]) > 0.05


def test_itmeden_toparlar():
    r = simule(p, _lqr_kontrolcu(), [0, 0, 0, 0], 5.0, itme=(1.0, 0.1, 2.0))
    assert not r["dustu"]
    assert np.max(np.abs(r["s"][:, 2])) > np.deg2rad(1)   # itme gercekten etkiledi
    assert abs(r["s"][r["t"] >= 4.0][0, 2]) < np.deg2rad(1)


def test_doyum_uygulaniyor():
    r = simule(p, _lqr_kontrolcu(R=np.array([[1e-6]])), [0, 0, D10, 0], 2.0)
    assert np.max(np.abs(r["u"])) <= p["tau_max"] + 1e-12


def test_pid_doyumda_windup_yok():
    pid = PID(kp=0.37, ki=0.5, kd=0.0176, dt=0.002, tau_max=p["tau_max"])
    for _ in range(5000):          # surekli buyuk hata -> cikis doyumda
        pid.adim(1.0, 0.0)
    assert abs(pid.integral) <= p["tau_max"] / pid.ki + 1e-12


def test_buyuk_aci_cokmez():
    r = simule(p, _lqr_kontrolcu(), [0, 0, np.deg2rad(30), 0], 3.0)
    assert isinstance(r["dustu"], bool)


def test_referans_json(tmp_path):
    yol = tmp_path / "referans.json"
    referans_yaz(str(yol))
    d = json.loads(yol.read_text())
    for k in ("p", "A", "B", "K_lqr", "K_place", "eig_A", "Q", "R", "kutuplar",
              "lqr_10_derece"):
        assert k in d
    assert np.allclose(np.array(d["A"]), A)
