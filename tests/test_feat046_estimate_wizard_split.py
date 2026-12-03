"""feat-046: 推定ウィザードの前半・後半のテスト（GPU・実データ不要）。

設計: docs/issues/feat-046-estimate-wizard-split/design.md §6.2
"""
import fcntl
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))

from test_feat045_estimate_wizard import (  # noqa: E402
    _answers1, _answers2, _inputs, _jobs, _make_files, _patch_exif, _run_both, ew, load_yaml_flat)


def _step1(tmp_path, monkeypatch):
    _patch_exif(monkeypatch)
    src, c2, c3, ply = _make_files(tmp_path)
    job = _jobs(tmp_path, monkeypatch)
    return src, c2, c3, ply, job


def test_1_step1_only(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    assert sorted(p.name for p in job.iterdir()) == ["crop_area.png", "original.png", "wizard_step1.yaml"]
    d = load_yaml_flat(str(job / "wizard_step1.yaml"))
    assert d == {"camera": "cam", "original": str(job.resolve() / "original.png")}
    out = capsys.readouterr().out
    assert "前半が終わりました" in out and "estimate_wizard_step2.py" in out and "job1" in out
    assert "2D 点 CSV ができたら、そのパスを入力してください" not in out


def test_2_both(tmp_path, monkeypatch):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert _run_both(src, "job1", c2, c3, ply) == 0
    assert sorted(p.name for p in job.iterdir()) == sorted([
        "original.png", "crop_area.png", "points_check.png", "points_2d_original.csv",
        "points_3d.csv", "point_cloud.ply", "job.yaml", "wizard_step1.yaml", ".wizard_step2.lock"])


def test_3_reask_job_name(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    (tmp_path / "EIL" / "half").mkdir()
    capsys.readouterr()
    ans = ["a/b", "none", "half", "job1", str(c2), str(c3), "y", str(ply), "n"]
    assert ew.main2([], input_fn=_inputs(ans)) == 0
    err = capsys.readouterr().err
    assert "英数字" in err and "ありません" in err and "前半が最後まで済んでいない" in err


def test_4_interrupt_and_rerun(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    capsys.readouterr()
    assert ew.main2([], input_fn=_inputs(["job1", str(c2), str(c3), "y"])) == 1
    assert "同じ作業フォルダ名（job1）で後半をもう一度実行すれば" in capsys.readouterr().out
    assert ew.main2([], input_fn=_inputs(_answers2("job1", c2, c3, ply))) == 0


def test_5_job_yaml_exists(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert _run_both(src, "job1", c2, c3, ply) == 0
    capsys.readouterr()
    assert ew.main2([], input_fn=_inputs(["job1"])) == 1
    out = capsys.readouterr().out
    assert "後半の入力が済んでいます" in out
    for c in ew.manual_commands(job.resolve() / "job.yaml"):
        assert c in out


def test_10_lock(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    capsys.readouterr()
    f = open(job / ".wizard_step2.lock", "a")
    fcntl.flock(f.fileno(), fcntl.LOCK_EX)
    try:
        assert ew.main2([], input_fn=_inputs(["job1"])) == 1
        assert "別のプロセスで実行中" in capsys.readouterr().err
    finally:
        f.close()
    assert ew.main2([], input_fn=_inputs(_answers2("job1", c2, c3, ply))) == 0


def test_11b_interrupt_after_publish(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    capsys.readouterr()
    real = os.replace

    def after(a, b):
        real(a, b)
        raise KeyboardInterrupt
    monkeypatch.setattr(ew.os, "replace", after)
    assert ew.main2([], input_fn=_inputs(_answers2("job1", c2, c3, ply))) == 1
    assert (job / "job.yaml").exists()
    out = capsys.readouterr().out
    assert "もう一度実行すれば" not in out
    for c in ew.manual_commands(job.resolve() / "job.yaml"):
        assert c in out


def test_6b_record_points_elsewhere(tmp_path, monkeypatch, capsys):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0
    capsys.readouterr()
    rec = job / "wizard_step1.yaml"
    rec.write_text(ew.format_step1_record("cam", src), encoding="utf-8")   # 作業フォルダ外の画像
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job2"))) == 0
    capsys.readouterr()
    ans = ["job1", "job2", str(c2), str(c3), "y", str(ply), "n"]
    assert ew.main2([], input_fn=_inputs(ans)) == 0
    err = capsys.readouterr().err
    assert "前半が最後まで済んでいない作業フォルダです" in err and "原本のコピー" in err


def test_11_interrupt_during_publish(tmp_path, monkeypatch):
    src, c2, c3, ply, job = _step1(tmp_path, monkeypatch)
    assert ew.main1([], input_fn=_inputs(_answers1(src, "job1"))) == 0

    def boom(a, b):
        raise KeyboardInterrupt
    with monkeypatch.context() as m:
        m.setattr(ew.os, "replace", boom)
        assert ew.main2([], input_fn=_inputs(_answers2("job1", c2, c3, ply))) == 1
    assert not (job / "job.yaml").exists()
    assert ew.main2([], input_fn=_inputs(_answers2("job1", c2, c3, ply))) == 0


def test_6_load_step1_record(tmp_path):
    job = tmp_path / "j"
    job.mkdir()
    orig = job / "original.png"
    orig.write_bytes(b"x")
    rec = job / "wizard_step1.yaml"
    rec.write_text(ew.format_step1_record("cam", orig.resolve()), encoding="utf-8")
    assert ew.load_step1_record(rec) == ("cam", orig.resolve())
    rec.write_text(f"camera: cam\n", encoding="utf-8")
    with pytest.raises(ValueError):
        ew.load_step1_record(rec)
    rec.write_text(f"camera: cam\noriginal: {orig.resolve()}\nextra: 1\n", encoding="utf-8")
    with pytest.raises(ValueError):
        ew.load_step1_record(rec)
    rec.write_text(ew.format_step1_record("cam 1", orig.resolve()), encoding="utf-8")
    with pytest.raises(ValueError):
        ew.load_step1_record(rec)
    rec.write_text(ew.format_step1_record("cam", orig.resolve()), encoding="utf-8")
    orig.unlink()
    with pytest.raises(ValueError):
        ew.load_step1_record(rec)
    with pytest.raises(ValueError):
        ew.load_step1_record(job / "none.yaml")


def test_7_format_step1_record():
    assert ew.format_step1_record("cam", Path("/x/original.jpg")).splitlines() == [
        "# 推定ウィザード前半の記録（estimate_wizard_step1.py が作成。estimate_wizard_step2.py が読む。feat-046）",
        "camera: cam", "original: /x/original.jpg"]


def test_8_old_command_is_module():
    r = subprocess.run([sys.executable, str(ew.PHASE4_DIR / "estimate_wizard.py")],
                       input="", capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout == ""


@pytest.mark.parametrize("script", ["estimate_wizard_step1.py", "estimate_wizard_step2.py"])
def test_9_help(script):
    r = subprocess.run([sys.executable, str(ew.PHASE4_DIR / script), "--help"],
                       capture_output=True, text=True)
    assert r.returncode == 0
