"""feat-047: 最終精緻化をループ結果の姿勢から始める（--init-pose-from-toml）の単体テスト

design.md §6.1 のテスト 1〜15 に対応する。GPU・PLY は使わない。
"""
import sys
import types
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "phase4"))

import estimate_intrinsics_loop as eil
import refine_extrinsics as rex
from estimate_intrinsics_loop import Params
from refine_extrinsics import MANUAL_WARN_PREFIX, decide_acceptance, process_camera
from test_feat041_intrinsics_loop import _bug006_setup

K = np.array([[1280.0, 0, 960.0], [0, 1280.0, 540.0], [0, 0, 1]])
D = np.zeros(4)


def _make_pose(center, axis_deg=(0.0, 0.0, 0.0)):
    """カメラ中心[m]と回転角[deg]から (rvec, tvec) を作る（test_feat026_refine と同じ）"""
    rx, ry, rz = np.deg2rad(axis_deg)
    R, _ = cv2.Rodrigues(np.array([rx, ry, rz], dtype=np.float64))
    rvec, _ = cv2.Rodrigues(R)
    tvec = -R @ np.asarray(center, dtype=np.float64)
    return rvec.flatten(), tvec.flatten()


P3 = np.array([[-1.0, -0.6, 3.0], [1.0, -0.6, 4.0], [-1.2, 0.5, 5.0], [1.2, 0.6, 6.0],
               [0.0, 0.0, 4.5], [-0.5, 0.3, 3.5], [0.6, -0.3, 5.5], [0.2, 0.7, 3.2]])
NAMES = [f"p{i}" for i in range(8)]


def _project(p3, rvec, tvec):
    proj, _ = cv2.projectPoints(np.asarray(p3, dtype=np.float64), rvec.reshape(3, 1),
                                tvec.reshape(3, 1), K, D)
    return proj.reshape(-1, 2)


P_TRUE = _make_pose((0.0, 0.0, 0.0))


def _validated(tmp_path, shifted=False):
    p2 = _project(P3 + np.array([1.0, 0.0, 0.0]), *P_TRUE) if shifted else _project(P3, *P_TRUE)
    return {"p3": P3.copy(), "p2": p2, "names": list(NAMES), "image_path": tmp_path / "q.png"}


def _samples(center, n=20, seed=0):
    rng = np.random.default_rng(seed)
    return [_make_pose(np.asarray(center) + rng.normal(scale=0.001, size=3),
                       axis_deg=rng.normal(scale=0.01, size=3)) for _ in range(n)]


def _cam_toml(rvec, tvec):
    return {"K": K, "D": D, "rvec": np.asarray(rvec, dtype=np.float64),
            "tvec": np.asarray(tvec, dtype=np.float64)}


def _patch_chain(monkeypatch, converge_center):
    """run_chain を置き換え、初期値を記録する。収束先は converge_center の周り。"""
    calls = []

    def fake(gaussians, cam, query_png, rvec0, tvec0, seed_series, tmp_dir, tag):
        calls.append((np.array(rvec0), np.array(tvec0)))
        return {"accepted": True, "samples": _samples(converge_center, seed=len(calls)),
                "diags": []}

    monkeypatch.setattr(rex, "run_chain", fake)
    return calls


def _no_pnp(monkeypatch):
    def boom(*a, **k):
        raise AssertionError("pnp_manual が呼ばれた")
    monkeypatch.setattr(rex, "pnp_manual", boom)


def _run(tmp_path, cam_toml, validated, **kw):
    lines = []
    res = process_camera("camA", cam_toml, validated, None, tmp_path, 5000, lines, **kw)
    return res, lines


def test_1_start_from_toml_pose(monkeypatch, tmp_path):
    rv_t, tv_t = _make_pose((0.1, 0.0, 0.0))
    calls = _patch_chain(monkeypatch, (0.0, 0.0, 0.0))
    _no_pnp(monkeypatch)
    res, lines = _run(tmp_path, _cam_toml(rv_t, tv_t), _validated(tmp_path),
                      init_pose_from_toml=True)
    assert len(calls) == 3
    assert np.allclose(calls[0][0], rv_t) and np.allclose(calls[0][1], tv_t)
    assert res["status"] == "accepted"
    assert "手動点PnP: 実行しない（--init-pose-from-toml）" in lines
    assert "チェーンA: 初期値=入力TOMLの姿勢(無摂動)" in lines


def test_2_manual_warning(monkeypatch, tmp_path, capsys):
    _patch_chain(monkeypatch, (0.0, 0.0, 0.0))
    _no_pnp(monkeypatch)
    res, lines = _run(tmp_path, _cam_toml(*P_TRUE), _validated(tmp_path, shifted=True),
                      init_pose_from_toml=True)
    assert res["status"] == "accepted"
    assert any("前提条件" in l and "満足" in l for l in lines)
    warns = [l for l in lines if l.startswith(MANUAL_WARN_PREFIX)]
    assert len(warns) == 1
    assert MANUAL_WARN_PREFIX in capsys.readouterr().out


def test_3_no_warning_when_consistent(monkeypatch, tmp_path):
    rv_t, tv_t = _make_pose((0.1, 0.0, 0.0))
    _patch_chain(monkeypatch, (0.0, 0.0, 0.0))
    _no_pnp(monkeypatch)
    _, lines = _run(tmp_path, _cam_toml(rv_t, tv_t), _validated(tmp_path),
                    init_pose_from_toml=True)
    assert not any(l.startswith(MANUAL_WARN_PREFIX) for l in lines)


@pytest.mark.parametrize("rot,trans", [([0.0, 0.0], [0.0, 0.0, 0.0]),
                                       ([0.0, 0.0, 0.0], [float("nan"), 0.0, 0.0])])
def test_4_invalid_toml_pose(monkeypatch, tmp_path, rot, trans):
    calls = _patch_chain(monkeypatch, (0.0, 0.0, 0.0))
    _no_pnp(monkeypatch)
    res, _ = _run(tmp_path, _cam_toml(rot, trans), _validated(tmp_path),
                  init_pose_from_toml=True)
    assert res["status"] == "failed" and res["stage"] == "入力TOMLの姿勢"
    assert calls == []


def test_5_default_unchanged(monkeypatch, tmp_path):
    calls = _patch_chain(monkeypatch, (0.0, 0.0, 0.0))
    validated = _validated(tmp_path, shifted=True)
    res_pnp = rex.pnp_manual(validated["p3"], validated["p2"], K, D)
    res, lines = _run(tmp_path, _cam_toml(*P_TRUE), validated)
    assert np.allclose(calls[0][0], res_pnp[0], atol=1e-6)
    assert np.allclose(calls[0][1], res_pnp[1], atol=1e-6)
    assert res["status"] == "failed" and res["stage"] == "前提条件違反"
    assert "チェーンA: 初期値=手動点PnP解(無摂動)" in lines
    assert not any(l.startswith(MANUAL_WARN_PREFIX) for l in lines)
    assert not any(l.startswith("初期姿勢:") for l in lines)


def test_6_precondition_violation(monkeypatch, tmp_path):
    _patch_chain(monkeypatch, (0.6, 0.0, 0.0))
    _no_pnp(monkeypatch)
    res, lines = _run(tmp_path, _cam_toml(*P_TRUE), _validated(tmp_path),
                      init_pose_from_toml=True)
    assert res["status"] == "failed" and res["stage"] == "前提条件違反"
    assert not any(l.startswith(MANUAL_WARN_PREFIX) for l in lines)


def test_7_config_yaml_key(tmp_path):
    base = {"toml": "a.toml", "ply": "a.ply", "images_dir": "imgs", "points_3d": "a.csv",
            "points_2d": "b.csv", "out_toml": "o.toml", "out_report": "o.txt"}

    def parse(extra):
        y = tmp_path / f"c{len(extra)}.yaml"
        y.write_text("".join(f"{k}: {v}\n" for k, v in {**base, **extra}.items()),
                     encoding="utf-8")
        return rex.parse_args_with_config(["--config", str(y)], rex.build_arg_parser(),
                                          rex.CONFIG_CONVERTERS, rex.REQUIRED_OPTIONS)

    assert parse({"init_pose_from_toml": "true"}).init_pose_from_toml is True
    assert parse({}).init_pose_from_toml is False


def _loop_run(monkeypatch, tmp_path, report, evaluated):
    _bug006_setup(monkeypatch, tmp_path)
    const = Params(1280.0, 960.0, 540.0, 0.0, 0.0, np.zeros(3), np.zeros(3))

    def const_run_loop_iteration(gaussians, params, image_path, i, tmp_dir):
        diag = {"matcher": "LoFTR", "matches": 1000, "N": 800, "inl": 700, "rmse": 1.0,
                "cover": 16, "lsq_status": 1, "elapsed": 0.1}
        return {"ok": True, "params": const, "diag": diag}

    monkeypatch.setattr(eil, "run_loop_iteration", const_run_loop_iteration)

    def fake_eval(*a, **k):
        evaluated.append(1)
        return {"n_valid": 100, "valid_ratio": 0.9, "median": 1.0, "p95": 2.0,
                "mean": 1.1, "max": 3.0, "judge": "OK"}

    monkeypatch.setattr(eil, "evaluate_and_write", fake_eval)

    def fake_run(cmd, **kwargs):
        Path(cmd[cmd.index("--out-report") + 1]).write_text(report, encoding="utf-8")
        src = Path(cmd[cmd.index("--toml") + 1]).read_text(encoding="utf-8")
        Path(cmd[cmd.index("--out-toml") + 1]).write_text(src, encoding="utf-8")
        return types.SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(eil.subprocess, "run", fake_run)
    out_dir = tmp_path / "out"
    code = eil.main(["--init-toml", "x.toml", "--camera", "camA", "--ply", "x.ply",
                     "--images-dir", str(tmp_path), "--points-3d", "a.csv",
                     "--points-2d", "b.csv", "--out-dir", str(out_dir),
                     "--tmp-dir", str(tmp_path / "wtmp")])
    return code, out_dir


def test_8_loop_copies_manual_warning(monkeypatch, tmp_path, capsys):
    evaluated: list = []
    report = ("手動点警告: 最終解の手動点再投影中央値=99.000px > 8.0px（…）\n"
              "  camA: 受理(単峰)\n")
    code, out_dir = _loop_run(monkeypatch, tmp_path, report, evaluated)
    assert code == 0
    text = (out_dir / "camA_loop_report.txt").read_text(encoding="utf-8")
    assert "手動点警告: 最終解の手動点再投影中央値=99.000px" in text
    assert "警告: 手動点警告:" in capsys.readouterr().out
    assert evaluated


def test_9_loop_no_warning(monkeypatch, tmp_path, capsys):
    evaluated: list = []
    code, out_dir = _loop_run(monkeypatch, tmp_path, "  camA: 受理(単峰)\n", evaluated)
    assert code == 0
    assert "手動点警告:" not in (out_dir / "camA_loop_report.txt").read_text(encoding="utf-8")
    assert "手動点警告:" not in capsys.readouterr().out


# ---- decide_acceptance（テスト 10〜15） ----

P1_C = (0.0, 0.0, 0.0)
P2_C = (0.3, 0.0, 0.0)


def _bimodal_chains(rmse_p1, rmse_p2, n1=40, n2=20):
    """60 サンプル（P2 は 3 つに 1 つ、i%3==2）を 3 チェーン × 20 に割り振る"""
    s1 = _samples(P1_C, n1, seed=1)
    s2 = _samples(P2_C, n2, seed=2)
    samples, rmses = [], []
    i1 = i2 = 0
    for i in range(n1 + n2):
        if i % 3 == 2 and i2 < n2:
            samples.append(s2[i2]); rmses.append(rmse_p2); i2 += 1
        else:
            samples.append(s1[i1]); rmses.append(rmse_p1); i1 += 1
    chains = []
    for c in range(3):
        sl = slice(c * 20, c * 20 + 20)
        chains.append({"accepted": True, "samples": samples[sl],
                       "diags": [{"rmse": 1.0}] + [{"rmse": r} for r in rmses[sl]]})
    return chains


def _p2_for(rvec, tvec):
    return _project(P3, rvec, tvec)


def _cdist(dec, center):
    rv, tv = dec["rvec"], dec["tvec"]
    R, _ = cv2.Rodrigues(np.asarray(rv, dtype=np.float64).reshape(3, 1))
    c = -R.T @ np.asarray(tv, dtype=np.float64).reshape(3)
    return float(np.linalg.norm(c - np.asarray(center)))


def test_10_arbitrate_second_peak():
    dec = decide_acceptance(_bimodal_chains(2.0, 1.0), P3, _p2_for(*P_TRUE), K, D,
                            arbitrate_by_matches=True)
    assert dec["accepted"] is True
    assert _cdist(dec, P2_C) < 0.005
    assert "第2峰採用" in dec["mode"] and "仲裁" in dec["mode"]


def test_11_arbitrate_first_peak():
    dec = decide_acceptance(_bimodal_chains(1.0, 2.0), P3, _p2_for(*P_TRUE), K, D,
                            arbitrate_by_matches=True)
    assert dec["accepted"] is True
    assert _cdist(dec, P1_C) < 0.005
    assert "第1峰採用" in dec["mode"]


def test_12_arbitrate_tie_first_cluster():
    dec = decide_acceptance(_bimodal_chains(1.5, 1.5), P3, _p2_for(*P_TRUE), K, D,
                            arbitrate_by_matches=True)
    assert _cdist(dec, P1_C) < 0.005


def test_13_manual_points_not_used():
    chains = _bimodal_chains(2.0, 1.0)
    d1 = decide_acceptance(chains, P3, _p2_for(*_make_pose(P1_C)), K, D, arbitrate_by_matches=True)
    d2 = decide_acceptance(chains, P3, _p2_for(*_make_pose(P2_C)), K, D, arbitrate_by_matches=True)
    assert d1["accepted"] == d2["accepted"] and d1["mode"] == d2["mode"]
    assert np.allclose(d1["rvec"], d2["rvec"]) and np.allclose(d1["tvec"], d2["tvec"])


def test_14_default_uses_manual_points():
    dec = decide_acceptance(_bimodal_chains(2.0, 1.0), P3, _p2_for(*_make_pose(P1_C)), K, D)
    assert "差=" in dec["mode"]
    assert dec["accepted"] is True
    assert _cdist(dec, P1_C) < 0.005


def test_15_total_occupancy_too_low():
    s1 = _samples(P1_C, 36, seed=1)
    s2 = _samples(P2_C, 14, seed=2)
    scattered = [_make_pose((1.0 + 0.5 * i, 0.0, 0.0)) for i in range(10)]
    samples = s1 + s2 + scattered
    chains = [{"accepted": True, "samples": samples[c * 20:c * 20 + 20],
               "diags": [{"rmse": 1.0}] * 21} for c in range(3)]
    dec = decide_acceptance(chains, P3, _p2_for(*P_TRUE), K, D, arbitrate_by_matches=True)
    assert dec["accepted"] is False
    assert dec["mode"].startswith("不受理(二峰だが合計占有率")
