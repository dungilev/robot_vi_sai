"""
my_robot — Package dieu khien va mo phong robot vi sai 2 banh (Do an 3)
"""
from .kinematics import forward_kinematics, inverse_kinematics, kanayama_err, wrap_to_pi, quat_to_yaw
from .trajectories import (
    get_trajectory_point,
    get_initial_pose,
    get_trajectory_duration,
    sample_trajectory_path,
)
from .controllers import ctrl_linear, ctrl_lyapunov, ctrl_fuzzy, ctrl_go_to_goal, GoToGoalResult
from .logging_utils import resolve_results_dir, discover_results_dir, write_csv_if_nonempty
from .metrics import (
    compute_gtg_metrics,
    compute_tracking_metrics,
    load_csv_dict,
    simulate_ideal_go_to_goal,
    simulate_ideal_tracking,
)

__all__ = [
    'forward_kinematics',
    'inverse_kinematics',
    'kanayama_err',
    'wrap_to_pi',
    'quat_to_yaw',
    'get_trajectory_point',
    'get_initial_pose',
    'get_trajectory_duration',
    'sample_trajectory_path',
    'ctrl_linear',
    'ctrl_lyapunov',
    'ctrl_fuzzy',
    'ctrl_go_to_goal',
    'GoToGoalResult',
    'resolve_results_dir',
    'discover_results_dir',
    'write_csv_if_nonempty',
    'compute_gtg_metrics',
    'compute_tracking_metrics',
    'load_csv_dict',
    'simulate_ideal_go_to_goal',
    'simulate_ideal_tracking',
]

