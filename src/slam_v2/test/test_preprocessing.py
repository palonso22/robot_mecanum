import numpy as np

from slam_v2.demo_preprocessing import synthetic_scan
from slam_v2.preprocessing import estimate_normals, is_usable, preprocess_scan

def test_is_usable():
    assert is_usable(np.zeros((300, 2)))
    assert not is_usable(np.zeros((10, 2)))
    assert is_usable(np.zeros((50, 2)))      # edge case: exactly the minimum


def test_normals_on_room_walls():
    points = preprocess_scan(synthetic_scan())
    normals = estimate_normals(points)
    assert normals.shape == points.shape
    assert np.allclose(np.linalg.norm(normals, axis=1), 1.0)     # unit length
    x, y = points[:, 0], points[:, 1]
    side_walls = (np.abs(x + 2) < 0.1) | (np.abs(x - 4) < 0.1)
    top_bottom = (np.abs(y + 1.5) < 0.1) | (np.abs(y - 2.5) < 0.1)
    corners = side_walls & top_bottom
    side_ok = np.mean(np.abs(normals[side_walls & ~corners, 0]) > 0.9)
    tb_ok = np.mean(np.abs(normals[top_bottom & ~corners, 1]) > 0.9)
    assert side_ok > 0.9 and tb_ok > 0.9


if __name__ == "__main__":
    test_is_usable()
    test_normals_on_room_walls()
    print("all tests passed")