"""bug-008: 4:3 以外の原本（16:9 など）で初期焦点距離が小さすぎる不具合のテスト（GPU・実データ不要）"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "phase4"))

import prepare_phone_photo as ppp
from render_keypoints import load_cameras_toml, select_camera


def test_1_initial_focal_px_16_9():
    f = ppp.initial_focal_px(23, 4000, 2252)
    assert abs(f - 23 * 5000 / 43.27 * 0.48) < 1e-9


def test_2_initial_focal_px_4_3_unchanged():
    f = ppp.initial_focal_px(23, 4000, 3000)
    assert abs(f - 23 * math.hypot(4000, 3000) / 43.27 * 0.48) < 1e-9


def test_3_initial_focal_px_5_4():
    f = ppp.initial_focal_px(23, 3750, 3000)
    assert abs(f - 23 * 5000 / 43.27 * (1920 / 3750)) < 1e-9


def test_4_prepare_16_9_same_as_4_3(monkeypatch, tmp_path):
    img = np.random.default_rng(0).integers(0, 255, (36, 64, 3), dtype=np.uint8)
    src = tmp_path / "orig.jpg"
    cv2.imwrite(str(src), img)
    monkeypatch.setattr(ppp, "read_exif", lambda path: {
        "Model": "Galaxy S25", "Orientation": 1, "FocalLength": 5.4,
        "FocalLengthIn35mmFilm": 24, "DigitalZoomRatio": 1.0, "Size": (64, 36)})
    csv_in = tmp_path / "p_in.csv"
    lines = ["ObjectName,camera_name,X,Y"]
    for k in range(6):
        lines.append(f"P{k},camA,{10 + k * 8},{12 + k * 4}")
    csv_in.write_text("\n".join(lines) + "\n", encoding="utf-8")
    out_toml = tmp_path / "init.toml"
    photo_info = tmp_path / "photo_info.yaml"
    photo_info.write_text("focal_length_35mm: 24\n", encoding="utf-8")
    code = ppp.main(["--image", str(src), "--photo-info", str(photo_info),
                     "--camera", "camA", "--images-dir", str(tmp_path / "images"),
                     "--init-toml", str(out_toml), "--points-2d-original", str(csv_in),
                     "--points-2d", str(tmp_path / "p_out.csv")])
    assert code == 0
    cam = select_camera(load_cameras_toml(str(out_toml)), "camA")
    assert abs(cam["K"][0, 0] - 24 * 80 / 43.27 * 30) < 1e-6
