import math

import numpy as np

from izci_mission_eval.pure_pursuit_follower import (
    compute_pure_pursuit_cmd,
    DEFAULT_WAYPOINTS,
    densify_waypoints,
)


def test_pure_pursuit_steers_toward_left_offset():
    """Rota solda kaldığında Pure Pursuit sola (+w) direksiyon kırmalı."""
    path = densify_waypoints([(0.0, 0.0), (5.0, 0.0)], spacing=0.1)
    # Araç rotanın 0.5 m sağında (y = -0.5) ve +X'e bakıyor -> sola (+w) kırmalı
    v, w, reached, _ = compute_pure_pursuit_cmd(1.0, -0.5, 0.0, path)
    assert not reached
    assert v > 0.0
    assert w > 0.1


def test_pure_pursuit_stops_at_goal():
    """Final hedefe tolerans içinde ulaşıldığında hız (0, 0) ve reached=True dönmeli."""
    path = densify_waypoints(DEFAULT_WAYPOINTS, spacing=0.15)
    gx, gy = DEFAULT_WAYPOINTS[-1]
    v, w, reached, _ = compute_pure_pursuit_cmd(gx + 0.05, gy - 0.05, 0.0, path)
    assert reached
    assert v == 0.0
    assert w == 0.0
