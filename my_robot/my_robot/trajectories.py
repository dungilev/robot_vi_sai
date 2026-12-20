"""
TRAJECTORIES.PY — Sinh quy dao mau (Duong tron & Hinh so 8) (Do an 3)
Chuyen doi 100% tu get_trajectory.m trong MATLAB:
  - Quy dao 1: Duong tron ban kinh R = 1.0 m, wc = 0.4 rad/s, T = 25s
  - Quy dao 2: Hinh so 8 chuan theo sach Klančar (Example 3.9 & 3.10), T = 30s
"""
import math
from typing import Dict, List, Tuple

TRAJECTORY_DURATIONS: Dict[str, float] = {
    'circle': 25.0,
    '1': 25.0,
    'figure8': 30.0,
    '2': 30.0,
}


def circle_trajectory(t: float, R: float = 1.0, wc: float = 0.4) -> Dict[str, float]:
    """
    Quy dao 1: Duong tron
      xr(t)   =  R * cos(wc * t)
      yr(t)   =  R * sin(wc * t)
      dxr(t)  = -R * wc * sin(wc * t)
      dyr(t)  =  R * wc * cos(wc * t)
      phir(t) = atan2(dyr, dxr)
      vr(t)   = R * wc = 0.40 m/s
      wr(t)   = wc     = 0.40 rad/s
    """
    xr = R * math.cos(wc * t)
    yr = R * math.sin(wc * t)
    dxr = -R * wc * math.sin(wc * t)
    dyr = R * wc * math.cos(wc * t)
    phir = math.atan2(dyr, dxr)
    vr = R * wc
    wr = wc
    return {
        'xr': xr,
        'yr': yr,
        'phir': phir,
        'vr': vr,
        'wr': wr,
        'dxr': dxr,
        'dyr': dyr
    }


def figure8_trajectory(t: float, T_period: float = 30.0) -> Dict[str, float]:
    """
    Quy dao 2: Hinh so 8 (Sach Klančar trang 105)
      freq = 2 * pi / 30
      xr(t)   = 1.1 + 0.7 * sin(freq * t)
      yr(t)   = 0.9 + 0.7 * sin(2 * freq * t)
      dxr(t)  = 0.7 * freq * cos(freq * t)
      dyr(t)  = 1.4 * freq * cos(2 * freq * t)
      ddxr(t) = -0.7 * freq^2 * sin(freq * t)
      ddyr(t) = -2.8 * freq^2 * sin(2 * freq * t)
      phir(t) = atan2(dyr, dxr)
      vr(t)   = sqrt(dxr^2 + dyr^2)
      wr(t)   = (dxr * ddyr - dyr * ddxr) / (dxr^2 + dyr^2)
    """
    freq = 2.0 * math.pi / T_period
    sin_ft = math.sin(freq * t)
    cos_ft = math.cos(freq * t)
    sin_2ft = math.sin(2.0 * freq * t)
    cos_2ft = math.cos(2.0 * freq * t)

    xr = 1.1 + 0.7 * sin_ft
    yr = 0.9 + 0.7 * sin_2ft
    dxr = 0.7 * freq * cos_ft
    dyr = 1.4 * freq * cos_2ft
    ddxr = -0.7 * (freq ** 2) * sin_ft
    ddyr = -2.8 * (freq ** 2) * sin_2ft

    phir = math.atan2(dyr, dxr)
    denom = dxr ** 2 + dyr ** 2
    vr = math.sqrt(denom)
    wr = (dxr * ddyr - dyr * ddxr) / denom if denom > 1e-9 else 0.0

    return {
        'xr': xr,
        'yr': yr,
        'phir': phir,
        'vr': vr,
        'wr': wr,
        'dxr': dxr,
        'dyr': dyr
    }


def get_trajectory_point(traj_type: str, t: float) -> Dict[str, float]:
    """Lay toa do va van toc tham chieu tai thoi diem t."""
    if traj_type in ('circle', '1', 1):
        return circle_trajectory(t)
    elif traj_type in ('figure8', '2', 2):
        return figure8_trajectory(t)
    else:
        raise ValueError(f"Khong ho tro quy dao: {traj_type}")


def get_trajectory_duration(traj_type: str) -> float:
    """Tra ve thoi luong chuan T_end (s) cua quy dao."""
    key = str(traj_type)
    if key not in TRAJECTORY_DURATIONS:
        raise ValueError(f"Khong ho tro quy dao: {traj_type}")
    return TRAJECTORY_DURATIONS[key]


def sample_trajectory_path(traj_type: str, dt: float = 0.2) -> List[Dict[str, float]]:
    """Sinh danh sach cac diem tham chieu tu t=0 den T_end de hien thi Path tren RViz."""
    if dt <= 0.0:
        raise ValueError("dt phai lon hon 0.")
    T_end = get_trajectory_duration(traj_type)
    points: List[Dict[str, float]] = []
    steps = max(1, int(round(T_end / dt)))
    for i in range(steps + 1):
        t = min(i * dt, T_end)
        points.append(get_trajectory_point(traj_type, t))
    return points


def get_initial_pose(traj_type: str) -> Tuple[float, float, float]:
    """
    Lay vi tri xuat phat q0 = (x0, y0, phi0) dong bo voi MATLAB:
      - Circle: [xr(0) + 0.25, yr(0) - 0.30, pi/4] = [1.25, -0.30, 0.7854]
      - Figure8: [1.1, 0.65, 0.0]
    """
    if traj_type in ('circle', '1', 1):
        pt0 = circle_trajectory(0.0)
        return pt0['xr'] + 0.25, pt0['yr'] - 0.30, math.pi / 4.0
    elif traj_type in ('figure8', '2', 2):
        return 1.10, 0.65, 0.0
    else:
        raise ValueError(f"Khong ho tro quy dao: {traj_type}")

