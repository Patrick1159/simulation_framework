import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import radius_check as rc  # noqa: E402

T = np.linspace(0.0, 10.0, 101)
GT = {1: (T, np.stack([T * 1.0, np.zeros_like(T)], axis=1)),                  # person walking +x at 1 m/s
      2: (T, np.stack([np.full_like(T, 5.0), np.full_like(T, 3.0)], axis=1))}  # cart standing at (5, 3)
KINDS = {1: "person", 2: "cart"}


def test_match_by_nearest_gt_within_distance_and_kind():
    samples = [(2.0, 7, 2.1, 0.1, 0.30),      # 0.14 m from person 1 at t=2
               (3.0, 7, 3.0, 0.0, 0.26),
               (4.0, 8, 5.2, 3.1, 0.51),      # cart
               (4.0, 9, 9.0, 9.0, 0.99)]      # near nobody: not matched
    m = rc.match_samples(samples, GT, KINDS, 0.5)
    assert sorted(m) == ["cart", "person"]
    assert m["person"]["r"] == [0.30, 0.26] and m["person"]["ids"] == {7}
    assert m["cart"]["r"] == [0.51]


def test_summarize_and_alarm_ok():
    m = rc.match_samples([(t, 1, t, 0.0, 0.25 + 0.01 * (i % 3)) for i, t in enumerate(np.linspace(1, 9, 50))], GT, KINDS)
    st = rc.summarize(m)
    assert st["person"]["n"] == 50 and 0.25 <= st["person"]["median"] <= 0.27
    assert rc.alarm_line("gt", "obstacles", st).endswith("ok")


def test_alarm_on_median_and_on_p95():
    big = rc.summarize({"person": {"r": [0.5] * 20, "ids": {1}}})
    assert "ALARM" in rc.alarm_line("dodt", "obstacles", big) and "median 0.500" in rc.alarm_line("dodt", "obstacles", big)
    tail = rc.summarize({"person": {"r": [0.3] * 90 + [0.8] * 10, "ids": {1}}})
    line = rc.alarm_line("fapp", "tracks", tail)
    assert "ALARM" in line and "p95" in line and "median" not in line.split("ALARM")[1]
    low = rc.summarize({"person": {"r": [0.15] * 10, "ids": {1}}})
    assert "ALARM" in rc.alarm_line("scot", "tracks", low)


def test_no_person_samples_is_reported_not_alarmed():
    assert "no matched samples" in rc.alarm_line("scot", "tracks", {})
    assert rc.match_samples([], GT, KINDS) == {}
