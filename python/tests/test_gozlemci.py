"""Gozlemci (full-order observer) ve MuJoCo dogrulamasi testleri."""
import numpy as np
import pytest

import gozlemci as GZ
import takip as T
from robot import dogrusallastir, parametreler

P = parametreler()
A, B = dogrusallastir(P)
L = GZ.gozlemci_kazanc(A)
KT = T.kazanclar(P)
TH0 = [0, 0, np.deg2rad(10), 0]


def test_gozlemci_kutuplari_ve_gozlenebilirlik():
    O = np.vstack([GZ.C_Y @ np.linalg.matrix_power(A, k) for k in range(4)])
    assert np.linalg.matrix_rank(O) == 4
    ev = np.sort(np.linalg.eigvals(A - L @ GZ.C_Y).real)
    assert np.allclose(ev, [-80, -80, -55, -50], atol=1e-6)


def test_ayrisma_ilkesi():
    K = KT["PP"].reshape(1, 4)
    Acl = np.block([[A, -B @ K], [L @ GZ.C_Y, A - B @ K - L @ GZ.C_Y]])
    ev = np.sort(np.linalg.eigvals(Acl).real)
    assert np.allclose(ev, sorted([-2, -3, -8, -9, -50, -55, -80, -80]), atol=1e-4)


def test_gurultusuzde_gozlemci_tam_durumla_ayni():
    import gurultu as G
    a = GZ.kosu(P, KT["PP"], L, 0, TH0, t_son=4)
    b = G.kosu(P, KT["PP"], 0, TH0, t_son=4)
    assert abs(np.abs(a["s"][:, 0]).max() - np.abs(b["s"][:, 0]).max()) < 1e-3


def test_gozlemci_tork_gurultusunu_azaltir():
    import gurultu as G
    for ad in ("PP", "LQR"):
        a = G.performans(GZ.kosu(P, KT[ad], L, 1, TH0), np.deg2rad(10))
        b = G.performans(G.kosu(P, KT[ad], 1, TH0), np.deg2rad(10))
        assert not a["dustu"]
        assert a["rms_tork_mNm"] < 0.7 * b["rms_tork_mNm"]


def test_gozlemci_paylari_azaltir():
    pg = GZ.paylar(A, B, KT["LQR"], L)
    assert 50 < pg["pm_deg"] < 60          # tam durumda 82.7 derece


def test_mujoco_tasarimla_ayni():
    pytest.importorskip("mujoco")
    import mujoco_dogrulama as MD
    mj = MD.kosu(KT["LQR"], 0, np.deg2rad(10), t_son=4)
    ds = GZ.kosu(P, KT["LQR"], L, 0, TH0, t_son=4)
    n = min(len(mj["t"]), len(ds["t"]))
    assert np.abs(mj["s"][:n, 2] - ds["s"][:n, 2]).max() < np.deg2rad(0.05)
