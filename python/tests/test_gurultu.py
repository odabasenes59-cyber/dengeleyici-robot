"""Gurultu karsilastirmasi testleri."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gurultu import SIGMA, kazanclar, kosu, performans  # noqa: E402
from kontrol import durum_geri_besleme, simule  # noqa: E402
from robot import parametreler  # noqa: E402

p = parametreler()
K = kazanclar(p)
S0 = [0, 0, np.deg2rad(10), 0]


def test_gurultu_kapali_eski_simulasyonla_ayni():
    r = kosu(p, K["LQR"], 0, S0, t_son=3)
    eski = simule(p, durum_geri_besleme(K["LQR"]), S0, 3, dt=0.001)
    assert np.allclose(r["s"], eski["s"], atol=1e-12)


def test_olcum_gurultusu_dogru_buyuklukte():
    r = kosu(p, K["LQR"], 1, S0, t_son=8)
    fark = r["olcum"] - r["s"]
    oran = fark.std(axis=0) / SIGMA
    assert np.all((oran > 0.8) & (oran < 1.2))


def test_lqr_torku_daha_gurultulu_ama_aci_daha_sakin():
    m = {ad: performans(kosu(p, Kv, 1, S0), S0[2]) for ad, Kv in K.items()}
    pp, lq = m["Kutup yerlestirme"], m["LQR"]
    assert not pp["dustu"] and not lq["dustu"]
    assert lq["rms_tork_mNm"] > 2 * pp["rms_tork_mNm"]
    assert lq["rms_theta_deg"] < pp["rms_theta_deg"]


def test_gurultu_torku_buyutur():
    for Kv in K.values():
        temiz = performans(kosu(p, Kv, 0, S0), S0[2])
        gur = performans(kosu(p, Kv, 1, S0), S0[2])
        assert gur["rms_tork_mNm"] > 10 * temiz["rms_tork_mNm"]
