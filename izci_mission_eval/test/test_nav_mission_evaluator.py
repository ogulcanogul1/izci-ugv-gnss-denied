from izci_mission_eval.nav_mission_evaluator import compute_nav_metrics
import numpy as np


def test_compute_nav_metrics_with_alignment():
    """Başlangıç ofseti olan SLAM ve kayan Odom yörüngeleri için ATE ve Cross-Track doğrulanır."""
    gt = np.array([[1.0, 2.0], [2.0, 2.0], [3.0, 2.0], [4.0, 2.0]])
    # SLAM harita çerçevesi (0, 0)'dan başlamış ama şekil birebir doğru
    map_est = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]])
    # Odometri ise giderek kaymış
    odom_est = np.array([[0.0, 0.0], [1.0, 0.2], [2.0, 0.5], [3.0, 0.9]])
    plan = np.array([[1.0, 2.0], [2.0, 2.0], [3.0, 2.0], [4.0, 2.0]])

    metrics = compute_nav_metrics(gt, map_est, odom_est, plan, 0.22, 0, align_initial=True)

    assert metrics['ate_rmse_m'] < 1e-9
    assert metrics['odom_ate_rmse_m'] > 0.40
    assert metrics['cross_track_rmse_m'] < 1e-9
    assert abs(metrics['total_distance_m'] - 3.0) < 1e-9
    assert metrics['collision_count'] == 0
