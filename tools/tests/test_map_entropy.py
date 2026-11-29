import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import map_entropy as me  # noqa: E402


def write_map(tmp_path, img, name="m"):
    Image.fromarray(img.astype(np.uint8)).save(tmp_path / f"{name}.pgm")
    meta = {
        "image": f"{name}.pgm",
        "mode": "trinary",
        "resolution": 0.05,
        "origin": 0.0,
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    (tmp_path / f"{name}.yaml").write_text(yaml.safe_dump(meta))
    return tmp_path / f"{name}.yaml"


def test_binary_entropy_values():
    assert me.binary_entropy(np.array([0.5]))[0] == pytest.approx(1.0)
    assert me.binary_entropy(np.array([0.0]))[0] < 1e-5
    assert me.binary_entropy(np.array([1.0]))[0] < 1e-5
    expected = me.binary_entropy(np.array([0.8]))[0]
    assert me.binary_entropy(np.array([0.2]))[0] == pytest.approx(expected)


def test_all_unknown_map_is_one_bit_per_cell(tmp_path):
    y = write_map(tmp_path, np.full((10, 10), 205))
    stats, _ = me.map_entropy(y)
    assert stats["mean_bits_per_cell"] == pytest.approx(1.0)
    assert stats["total_bits"] == pytest.approx(100.0)
    assert stats["unknown_cells"] == 100


def test_fully_known_map_has_low_entropy(tmp_path):
    img = np.full((10, 10), 254)
    img[:, 0] = 0
    y = write_map(tmp_path, img)
    stats, _ = me.map_entropy(y)
    assert stats["unknown_cells"] == 0
    assert stats["mean_bits_per_cell"] < 0.05


def test_more_unknown_means_more_entropy(tmp_path):
    a = np.full((10, 10), 254)
    b = a.copy()
    b[:5] = 205
    sa, _ = me.map_entropy(write_map(tmp_path, a, "a"))
    sb, _ = me.map_entropy(write_map(tmp_path, b, "b"))
    assert sb["total_bits"] > sa["total_bits"]


def test_image_path_is_relative_to_yaml(tmp_path, monkeypatch):
    y = write_map(tmp_path, np.full((4, 4), 205))
    monkeypatch.chdir("/")
    stats, _ = me.map_entropy(y)
    assert stats["cells_counted"] == 16


def test_legacy_method_drops_free_cells_and_scores_unknown_below_one_bit(tmp_path):
    img = np.full((10, 10), 205)
    img[:5] = 254  # free, excluded by the legacy mask
    stats, _ = me.map_entropy(write_map(tmp_path, img), legacy=True)
    expected = me.binary_entropy(np.array([205 / 255]))[0]
    assert stats["cells_counted"] == 50
    assert stats["mean_bits_per_cell"] == pytest.approx(expected, rel=1e-3)
    assert stats["mean_bits_per_cell"] < 0.75
