"""Task 1 testleri: model, denge noktalari, dogrusallastirma."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robot import (dinamik, dogrusallastir, kontrol_edilebilir_mi,  # noqa: E402
                   parametreler, sayisal_jacobian)

p = parametreler()


def test_denge_noktalari():
    # Dik (theta=0) ve sarkik (theta=pi) durumlarda tum turevler sifir olmali
    assert np.allclose(dinamik(np.zeros(4), 0.0, p), 0, atol=1e-12)
    assert np.allclose(dinamik(np.array([0, 0, np.pi, 0]), 0.0, p), 0, atol=1e-12)


def test_dik_kararsiz():
    A, _ = dogrusallastir(p)
    assert np.max(np.real(np.linalg.eigvals(A))) > 0


def test_sarkik_kararli():
    A, _ = dogrusallastir(p, np.array([0, 0, np.pi, 0]))
    assert np.max(np.real(np.linalg.eigvals(A))) <= 1e-9


def test_analitik_esittir_sayisal():
    for s0 in (np.zeros(4), np.array([0, 0, np.pi, 0])):
        A, B = dogrusallastir(p, s0)
        An, Bn = sayisal_jacobian(p, s0)
        assert np.allclose(A, An, rtol=1e-5, atol=1e-6)
        assert np.allclose(B, Bn, rtol=1e-5, atol=1e-6)


def test_kontrol_edilebilir():
    A, B = dogrusallastir(p)
    assert kontrol_edilebilir_mi(A, B)


def test_A_yapisi():
    A, B = dogrusallastir(p)
    assert A[0, 1] == 1 and A[2, 3] == 1
    assert np.all(A[:, 0] == 0)  # konum x dinamigi etkilemez
    assert B.shape == (4, 1)
