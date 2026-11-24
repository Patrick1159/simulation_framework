import numpy as np

from scot_bench.io_csv import gt_speed_from_positions, gt_velocity_check


def _rows(planned: bool):
    # pedestrian held at x=0 until t=3, then walks +x at 1 m/s; 50 Hz GT samples
    t = np.arange(0.0, 8.0, 0.02)
    x = np.maximum(t - 3.0, 0.0)
    vx = np.ones_like(t) if planned else (t >= 3.0).astype(float)     # planned velocity (old node) vs actual velocity
    return [(ti, 101, xi, 0.0, vi, 0.0) for ti, xi, vi in zip(t, x, vx)]


def test_actual_velocity_columns_pass_the_check_planned_ones_are_flagged():
    ok = gt_velocity_check(_rows(planned=False))
    assert ok["n_flagged"] == 0
    bad = gt_velocity_check(_rows(planned=True))
    assert bad["n_flagged"] >= 140                      # the 3 s hold (150 samples) minus the kink
    assert bad["max_err"] > 0.9
    assert bad["per_id"][101][2] is not None and bad["per_id"][101][2] < 0.1


def test_speed_from_positions_ignores_the_velocity_column():
    rows = _rows(planned=True)
    t = np.array([r[0] for r in rows]); xy = np.array([[r[2], r[3]] for r in rows])
    sp, _ = gt_speed_from_positions(t, xy)
    assert sp[t < 2.5].max() < 1e-9 and abs(sp[t > 4].mean() - 1.0) < 1e-9
