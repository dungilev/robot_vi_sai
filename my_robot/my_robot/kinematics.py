"""
KINEMATICS.PY — Dong hoc thuan, nghich va sai so Kanayama (Do an 3)
Chuyen doi 100% tu cac file MATLAB:
  - forward_kinematics.m
  - inverse_kinematics.m
  - kanayama_err.m
"""
import math
from typing import Tuple


def wrap_to_pi(angle: float) -> float:
    """Chuan hoa goc ve khoang [-pi, pi] giong wrapToPi trong MATLAB."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Chuyen doi quaternion sang goc yaw (huong quay quanh truc Z)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def forward_kinematics(wL: float, wR: float, r: float = 0.10, L: float = 0.50) -> Tuple[float, float]:
    """
    Dong hoc thuan (Eq. 2.1): Tu toc do goc 2 banh xe -> Van toc than xe
    v = r * (wR + wL) / 2
    w = r * (wR - wL) / L
    """
    v = r * (wR + wL) / 2.0
    w = r * (wR - wL) / L
    return v, w


def inverse_kinematics(
    v_cmd: float,
    w_cmd: float,
    r: float = 0.10,
    L: float = 0.50,
    v_max: float = 0.80,
    w_max: float = 3.00
) -> Tuple[float, float, float, float]:
    """
    Dong hoc nghich: Gioi han bao hoa van toc va tinh toc do goc cap cho 2 banh xe.
    Tra ve: (wR, wL, v_sat, w_sat)
    """
    v_sat = max(min(v_cmd, v_max), -v_max)
    w_sat = max(min(w_cmd, w_max), -w_max)

    wR = (v_sat + w_sat * L / 2.0) / r
    wL = (v_sat - w_sat * L / 2.0) / r
    return wR, wL, v_sat, w_sat


def kanayama_err(
    xr: float, yr: float, phir: float,
    x: float, y: float, phi: float
) -> Tuple[float, float, float, float]:
    """
    Phep bien doi sai so Kanayama sang he toa do cuc bo than xe (Eq. 3.35):
      ex   =  cos(phi) * dx + sin(phi) * dy
      ey   = -sin(phi) * dx + cos(phi) * dy
      ephi = wrapToPi(phir - phi)
      ed   = sqrt(dx^2 + dy^2)
    Tra ve: (ex, ey, ephi, ed)
    """
    dx = xr - x
    dy = yr - y

    ex = math.cos(phi) * dx + math.sin(phi) * dy
    ey = -math.sin(phi) * dx + math.cos(phi) * dy
    ephi = wrap_to_pi(phir - phi)
    ed = math.hypot(dx, dy)
    return ex, ey, ephi, ed

