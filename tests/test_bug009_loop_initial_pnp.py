"""bug-009: 推定ループの最初の手動点 PnP を全点で解く（pnp_all_points）の単体テスト

investigation.md §1.5 の自動テスト 1〜8（4b 含む）に対応する。GPU・実データは使わない。
"""
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "phase4"))

import estimate_intrinsics_loop as eil
import refine_extrinsics as rex
from test_feat041_intrinsics_loop import _bug006_args, _bug006_setup

P = np.array([(0, 0, 5), (1, 0, 6), (0, 1, 5.5), (1, 1, 7), (-1, 0.5, 6.5), (0.5, -1, 5)],
             dtype=np.float64)
K = np.array([[1280.0, 0, 960.0], [0, 1280.0, 540.0], [0, 0, 1]])
D = np.zeros(4)
RVEC = np.array([0.05, -0.03, 0.02])
TVEC = np.array([0.1, -0.2, 0.3])


def _project():
    p2, _ = cv2.projectPoints(P, RVEC, TVEC, K, D)
    return p2.reshape(-1, 2)


def _center(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    return -R.T @ np.asarray(tvec, dtype=np.float64)


def test_1_exact():
    res = eil.pnp_all_points(P, _project(), K, D)
    assert res is not None
    rvec, tvec = res
    assert rvec.shape == (3,) and tvec.shape == (3,)
    assert rvec.dtype == np.float64 and tvec.dtype == np.float64
    assert np.allclose(rvec, RVEC, atol=1e-6)
    assert np.allclose(tvec, TVEC, atol=1e-6)


def test_2_wrong_focal_length():
    K2 = K.copy()
    K2[0, 0] = K2[1, 1] = 1180.0
    p2 = _project()
    res = eil.pnp_all_points(P, p2, K2, D)
    assert res is not None
    proj, _ = cv2.projectPoints(P, res[0], res[1], K2, D)
    err = np.linalg.norm(proj.reshape(-1, 2) - p2, axis=1)
    assert np.all(np.isfinite(err))
    assert np.isfinite(rex.median_reproj_px(P, p2, res[0], res[1], K2, D))


def test_3_one_point_shifted():
    p2 = _project()
    p2[0] += (20.0, 0.0)
    res = eil.pnp_all_points(P, p2, K, D)
    assert res is not None
    dist = np.linalg.norm(_center(*res) - _center(RVEC, TVEC))
    assert 1e-4 < dist < 0.5


def test_4_sqpnp_fails(monkeypatch):
    monkeypatch.setattr(eil.cv2, "solvePnP",
                        lambda *a, **k: (False, np.zeros((3, 1)), np.zeros((3, 1))))
    assert eil.pnp_all_points(P, _project(), K, D) is None


def test_4b_iterative_fails(monkeypatch):
    calls = []

    def fake(*a, **k):
        calls.append(k)
        if len(calls) == 1:
            return True, np.zeros((3, 1)), np.ones((3, 1))
        return False, np.zeros((3, 1)), np.ones((3, 1))

    monkeypatch.setattr(eil.cv2, "solvePnP", fake)
    assert eil.pnp_all_points(P, _project(), K, D) is None
    assert [c["flags"] for c in calls] == [cv2.SOLVEPNP_SQPNP, cv2.SOLVEPNP_ITERATIVE]
    assert calls[1]["useExtrinsicGuess"] is True


def test_5_nan(monkeypatch):
    monkeypatch.setattr(eil.cv2, "solvePnP",
                        lambda *a, **k: (True, np.full((3, 1), np.nan), np.zeros((3, 1))))
    assert eil.pnp_all_points(P, _project(), K, D) is None


def test_6_cv2_error(monkeypatch):
    def raiser(*a, **k):
        raise cv2.error("x")

    monkeypatch.setattr(eil.cv2, "solvePnP", raiser)
    assert eil.pnp_all_points(P, _project(), K, D) is None


def test_7_report_line(monkeypatch, tmp_path):
    _bug006_setup(monkeypatch, tmp_path)
    out = tmp_path / "out"
    assert eil.main(_bug006_args(tmp_path, "camA", out)) == 3
    text = (out / "camA_loop_report.txt").read_text(encoding="utf-8")
    assert ("手動点PnP: 手動点数=6 全点使用（外れ値除去なし） median_reproj_px=0.000"
            in text)


def test_8_pnp_failure(monkeypatch, tmp_path, capsys):
    _bug006_setup(monkeypatch, tmp_path)
    monkeypatch.setattr(eil, "pnp_all_points", lambda *a, **k: None)
    out = tmp_path / "out"
    assert eil.main(_bug006_args(tmp_path, "camA", out)) == 1
    assert "手動点PnPに失敗しました" in capsys.readouterr().err
