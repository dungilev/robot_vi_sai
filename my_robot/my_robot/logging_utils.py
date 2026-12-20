"""
LOGGING_UTILS.PY — Tien ich luu va tim kiem file CSV thuc nghiem an toan (khong phu thuoc rclpy).
"""
import csv
import glob
import os
from typing import Any, List, Optional, Sequence


def resolve_results_dir(configured_dir: str = '') -> str:
    """
    Xac dinh thu muc luu CSV theo tham so output_dir.
    Neu de trong, mac dinh luu vao <thu muc lam viec hien tai>/results (ngoai src/).
    """
    cleaned = str(configured_dir).strip() if configured_dir is not None else ''
    if cleaned:
        return os.path.abspath(os.path.expanduser(cleaned))
    return os.path.abspath(os.path.join(os.getcwd(), 'results'))


def discover_results_dir(cli_dir: str = '', package_root: Optional[str] = None) -> str:
    """
    Tim thu muc chua du lieu CSV theo thu tu uu tien cho plot_results.py:
      1. --results-dir neu nguoi dung chi dinh
      2. ./results (neu khong trung <package_root>/results)
      3. ~/ros2_ws/results (thu muc ket qua chuan ngoai src/)
      4. <package_root>/results va ~/ros2_ws/src/my_robot/results (fallback cu)
    """
    if cli_dir and cli_dir.strip():
        return os.path.abspath(os.path.expanduser(cli_dir.strip()))

    cwd_results = os.path.abspath(os.path.join(os.getcwd(), 'results'))
    pkg_results = os.path.abspath(os.path.join(package_root, 'results')) if package_root else None
    ws_results = os.path.expanduser('~/ros2_ws/results')
    legacy_results = os.path.expanduser('~/ros2_ws/src/my_robot/results')

    candidates: List[str] = []
    if cwd_results != pkg_results:
        candidates.append(cwd_results)
    candidates.append(ws_results)
    if pkg_results:
        candidates.append(pkg_results)
    candidates.append(legacy_results)

    # Loai trung lap giu thu tu uu tien
    ordered: List[str] = []
    for path in candidates:
        if path not in ordered:
            ordered.append(path)

    for path in ordered:
        if os.path.isdir(path) and glob.glob(os.path.join(path, '*.csv')):
            return path

    for path in ordered:
        if os.path.isdir(path):
            return path

    return ordered[0]


def write_csv_if_nonempty(
    csv_path: str,
    headers: Sequence[str],
    rows: Sequence[Sequence[Any]],
) -> bool:
    """
    Ghi file CSV mot cach an toan:
      - Khong ghi neu rows rong (tranh ghi de file cu bang file chi co header).
      - Ghi qua file tam roi doi ten atomic de tranh hong file neu bi ngat giua chung.
    Tra ve True neu da ghi file thanh cong, False neu bo qua do khong co du lieu.
    """
    if not rows:
        return False

    parent_dir = os.path.dirname(os.path.abspath(csv_path))
    os.makedirs(parent_dir, exist_ok=True)
    tmp_path = f"{csv_path}.tmp"

    with open(tmp_path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(list(headers))
        writer.writerows(rows)

    os.replace(tmp_path, csv_path)
    return True
