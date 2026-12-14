import numpy as np
import pytest

from scot_bench import free_space as fs


def test_occgrid_matches_threshold_rule(tmp_path):
    pil = pytest.importorskip("PIL.Image")
    img = np.full((40, 60), 255, np.uint8)
    img[:, 0] = 0; img[:, -1] = 0; img[0, :] = 0; img[-1, :] = 0      # border wall
    img[10:20, 30:32] = 0                                              # pillar
    img[25:30, 10:15] = 205                                            # unknown gray block: NOT free
    pil.fromarray(img, "L").save(str(tmp_path / "map.png"))
    (tmp_path / "map.yaml").write_text("image: map.png\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    m = fs.load_map(str(tmp_path))
    # world (x, y): pixel col = x/0.1, row = h-1-y/0.1
    assert m.signed_clearance([[1.0, 3.0]])[0] > 0.2                  # free
    assert m.signed_clearance([[3.05, 2.5]])[0] < 0.0                 # inside the pillar
    assert m.signed_clearance([[1.2, 1.2]])[0] < 0.0                  # unknown gray block counts as non-free (rows 25-29 -> y 0.9-1.4, cols 10-14 -> x 1.0-1.5)
    assert m.signed_clearance([[-5.0, 1.0]])[0] < 0.0                 # outside the image
    assert m.bounds() == pytest.approx((0.0, 6.0, 0.0, 4.0))


def test_static_clearance_is_the_minimum_over_map_and_polygons(tmp_path):
    wall = np.array([[4.0, -1.0], [6.0, -1.0], [6.0, 1.0], [4.0, 1.0]])
    clear = fs.static_clearance_fn(None, [wall])
    assert clear([[3.0, 0.0], [5.0, 0.0], [7.5, 0.0], [5.0, 3.0]]) == pytest.approx([1.0, 0.0, 1.5, 2.0])

    class Hall:                                                        # anything with signed_clearance(xy)
        def signed_clearance(self, p):
            return np.asarray(p, float)[:, 0]                          # clearance = x: a wall at x = 0
    both = fs.static_clearance_fn(Hall(), [wall])
    assert both([[0.4, 0.0], [3.5, 0.0]]) == pytest.approx([0.4, 0.5])
