"""水平等效重心偏移的独立盲估核心。

运行时只使用 IMU 倾角、自身油门/推力估计和云台输出，不导入 MuJoCo、不读取
仿真设置、配重舵机、注入偏移或真实姿态。下面冻结的刚体质量、质心与几何量
来自 CAD 名义模型和已声明的装配质量，用于重建准静态重力矩残差。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from datetime import datetime
import math
from typing import Iterable, Mapping


NOMINAL_GRAVITY = 9.80665
NOMINAL_MAX_THRUST_N = 12.0
NOMINAL_MOTOR_TAU_S = 0.08
NOMINAL_AZIMUTH_ZERO_RAD = 2.549780032225277

# 冻结名义模型：位置为各父刚体系坐标，四元数为 wxyz，质量为 kg。
_BODY_GEOMETRY = {
    "outer_frame": {
        "mass": 0.807785395378,
        "ipos": (0.00386403091391, 0.0, -0.0278301055879),
        "pos": (0.0, 0.0, 0.34000000298),
        "quat": (0.9976217695465673, 0.0, 0.06892608306567011, 0.0),
    },
    "rocket_body": {
        "mass": 1.250606712674929,
        "ipos": (-0.014019673317938165, -0.0009244295572389187, 0.03912268713169298),
        "pos": (0.0, 0.0, 0.0),
        "quat": (0.9984501217632434, -0.05512507847341344, 0.0, -0.007653762098771865),
    },
    "azimuth_stage": {
        "mass": 0.19207699791149552,
        "ipos": (0.0031429624080180608, 0.0029884765300232157, -0.024013167884769017),
        "pos": (0.0117341491358, 0.00815553455445, -0.0711017490222),
        "quat": (1.0, 0.0, 0.0, 0.0),
    },
    "thrust_unit": {
        "mass": 0.34234061193320275,
        "ipos": (0.007050653296617471, 0.00369505076461411, -0.03309745895158051),
        "pos": (0.00535414122292, 0.00435372327694, -0.0385624025495),
        "quat": (0.9995783539516833, -0.016412847063294798, 0.02394894793769241, 0.00042503552589786533),
    },
}
_JOINT_AXES = {
    "stand_outer": (0.0, -1.0, 0.0),
    "stand_inner": (0.9904983901464096, 0.0, 0.13752432191205688),
    "tvc_azimuth": (-0.13667239879797075, -0.11113524637997621, 0.9843625411497893),
    "tvc_elevation": (0.5652501576141059, -0.8247896628951545, -0.014638008694002743),
}
_BODY_REFERENCE_QUAT = (-0.0038360039508016264, -0.06881925602972919, -0.05552152217522354, 0.9960755772774224)
_THRUST_POINT_LOCAL = (0.014149443498, 0.00957158172548, -0.071496507411)
_THRUST_DIRECTION_LOCAL = (-0.1836653852638226, -0.14313047398080375, 0.9725125673604029)
_NOMINAL_SERVO_CENTER = (1538.0, 1796.0)
_NOMINAL_SERVO_DIRECTION = (1.0, -1.0)
# LX-824：方位不变，俯仰等效中位 1500 µs、实体 240°/2000 µs。
_LX824_SERVO_CENTER = (1538.0, 1500.0)
_LEGACY_ELEVATION_RAD_PER_US = math.pi / 2000.0
_LX824_ELEVATION_RAD_PER_US = math.radians(240.0) / 2000.0
NOMINAL_MOVING_MASS_KG = sum(body["mass"] for body in _BODY_GEOMETRY.values())
NOMINAL_ROCKET_BODY_MASS_FRACTION = (
    _BODY_GEOMETRY["rocket_body"]["mass"] / NOMINAL_MOVING_MASS_KG
)


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mat_vec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def _transpose(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def _add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def _scale(a, scale):
    return tuple(value * scale for value in a)


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _quat_matrix(quat):
    w, x, y, z = quat
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def _axis_rotation(axis, angle):
    length = math.sqrt(_dot(axis, axis))
    x, y, z = (component / length for component in axis)
    c, s = math.cos(angle), math.sin(angle)
    t = 1 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _wrap_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def nominal_geometry(q_azimuth_relative, q_elevation):
    """由冻结名义模型求单位推力控制力矩系数与活动总装质心。"""
    outer = _BODY_GEOMETRY["outer_frame"]
    rocket = _BODY_GEOMETRY["rocket_body"]
    azimuth = _BODY_GEOMETRY["azimuth_stage"]
    thrust = _BODY_GEOMETRY["thrust_unit"]

    # q_azimuth_relative 已扣除 CAD 方位几何零位；两个倾斜关节取竖直零位。
    r_outer = _quat_matrix(outer["quat"])
    p_outer = outer["pos"]
    r_rocket = _mat_mul(r_outer, _quat_matrix(rocket["quat"]))
    p_rocket = p_outer
    r_azimuth = _mat_mul(
        _mat_mul(r_rocket, _quat_matrix(azimuth["quat"])),
        _axis_rotation(_JOINT_AXES["tvc_azimuth"], q_azimuth_relative + NOMINAL_AZIMUTH_ZERO_RAD),
    )
    p_azimuth = _add(p_rocket, _mat_vec(r_rocket, azimuth["pos"]))
    r_thrust = _mat_mul(
        _mat_mul(r_azimuth, _quat_matrix(thrust["quat"])),
        _axis_rotation(_JOINT_AXES["tvc_elevation"], q_elevation),
    )
    p_thrust = _add(p_azimuth, _mat_vec(r_azimuth, thrust["pos"]))

    r_reference = _mat_mul(r_rocket, _quat_matrix(_BODY_REFERENCE_QUAT))
    p_reference = p_rocket
    thrust_point = _add(p_thrust, _mat_vec(r_thrust, _THRUST_POINT_LOCAL))
    force = _mat_vec(r_thrust, _THRUST_DIRECTION_LOCAL)
    torque_world = _cross(_sub(thrust_point, p_reference), force)
    torque_rocket = _mat_vec(_transpose(r_rocket), torque_world)
    mount_rotation = _mat_mul(_transpose(r_rocket), r_reference)
    torque_per_newton = _mat_vec(_transpose(mount_rotation), torque_rocket)

    poses = {
        "outer_frame": (r_outer, p_outer),
        "rocket_body": (r_rocket, p_rocket),
        "azimuth_stage": (r_azimuth, p_azimuth),
        "thrust_unit": (r_thrust, p_thrust),
    }
    com_numerator = (0.0, 0.0, 0.0)
    for name, body in _BODY_GEOMETRY.items():
        rotation, position = poses[name]
        com_numerator = _add(
            com_numerator,
            _scale(_add(position, _mat_vec(rotation, body["ipos"])), body["mass"]),
        )
    com_world = _scale(com_numerator, 1.0 / NOMINAL_MOVING_MASS_KG)
    nominal_com = _mat_vec(_transpose(r_reference), _sub(com_world, p_reference))
    return torque_per_newton, nominal_com


@dataclass(frozen=True)
class EstimatorTuning:
    window_s: float = 1.5
    max_dt_s: float = 0.25
    gyro_limit_dps: float = 0.6
    tilt_step_deg: float = 0.3
    tilt_range_deg: float = 0.5
    pwm_step_us: float = 8.0
    pwm_range_us: float = 12.0
    throttle_step_pct: float = 0.6
    throttle_range_pct: float = 1.0
    min_thrust_n: float = 0.5
    min_throttle_pct: float = 20.0
    max_abs_mm: float = 50.0
    nominal_dt_s: float = 0.02


_REQUIRED_FIELDS = (
    "time_s",
    "est_x_deg",
    "est_y_deg",
    "gyro_x_dps",
    "gyro_y_dps",
    "throttle_pct",
    "pwm_azimuth_us",
    "pwm_elevation_us",
    "servo_center_azimuth_us",
    "servo_center_elevation_us",
    "servo_direction_azimuth",
    "servo_direction_elevation",
)


def normalize_observation(raw: Mapping) -> dict:
    """复制白名单观测字段，避免上游遥测附带真值或隐藏标签进入估算器。"""
    normalized = {}
    for key in _REQUIRED_FIELDS:
        value = raw.get(key)
        if key == "time_s" and value is None:
            value = raw.get("time")
        normalized[key] = value
    normalized["limited"] = bool(raw.get("limited", False))
    return normalized


def _iso_now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _base_result(state, *, available=True, calibrated=False, valid=False, frozen=False,
                 reason="", x_mm=None, y_mm=None, window_s=None, **extra):
    result = {
        "available": bool(available),
        "calibrated": bool(calibrated),
        "valid": bool(valid),
        "frozen": bool(frozen),
        "state": state,
        "reason": reason,
        "x_mm": x_mm,
        "y_mm": y_mm,
        "window_s": window_s,
        "updated_at": _iso_now(),
        "source": "frozen_nominal_model",
    }
    result.update(extra)
    return result


class CgOffsetEstimator:
    """相对初稳态的总装等效水平重心偏移估计器。"""

    def __init__(self, tuning: EstimatorTuning | None = None):
        self.tuning = tuning or EstimatorTuning()
        self.reset()

    def reset(self):
        self._calibration_valid = False
        self._calibration_profile = None
        self._elevation_rad_per_us = _LEGACY_ELEVATION_RAD_PER_US
        self._last_time = None
        self._last_raw = None
        self._thrust_n = 0.0
        self._stable = deque()
        self._baseline_ready = False
        self._baseline_residual = None
        self._last_valid = None
        self._last_window_s = None
        self._last_result = _base_result("unavailable", calibrated=False, reason="尚无观测数据")

    def _keep(self, result):
        self._last_result = result
        return result

    def _freeze(self, state, reason):
        held = self._last_valid or {}
        self._stable.clear()
        return self._keep(
            _base_result(
                state,
                calibrated=self._calibration_valid,
                frozen=True,
                reason=reason,
                x_mm=held.get("x_mm"),
                y_mm=held.get("y_mm"),
                window_s=self._last_window_s,
                baseline_ready=self._baseline_ready,
                thrust_n=self._thrust_n,
            )
        )

    def update(self, observation: Mapping) -> dict:
        obs = normalize_observation(observation)
        values = {}
        for key in _REQUIRED_FIELDS:
            value = obs[key]
            if value is None or isinstance(value, bool):
                self._calibration_valid = False
                return self._keep(
                    _base_result(
                        "unavailable", available=False, reason=f"缺少观测字段 {key}"
                    )
                )
            try:
                values[key] = float(value)
            except (TypeError, ValueError):
                self._calibration_valid = False
                return self._keep(
                    _base_result(
                        "unavailable", available=False, reason=f"观测字段非数值 {key}"
                    )
                )
            if not math.isfinite(values[key]):
                self._calibration_valid = False
                return self._keep(
                    _base_result(
                        "unavailable", available=False, reason=f"观测字段非有限 {key}"
                    )
                )

        centers = (
            values["servo_center_azimuth_us"],
            values["servo_center_elevation_us"],
        )
        directions = (
            values["servo_direction_azimuth"],
            values["servo_direction_elevation"],
        )
        direction_matches = (
            abs(directions[0] - _NOMINAL_SERVO_DIRECTION[0]) <= 1e-9
            and abs(directions[1] - _NOMINAL_SERVO_DIRECTION[1]) <= 1e-9
        )
        if direction_matches and abs(centers[0] - _NOMINAL_SERVO_CENTER[0]) <= 4.0:
            if abs(centers[1] - _NOMINAL_SERVO_CENTER[1]) <= 4.0:
                profile = "legacy-180"
            elif abs(centers[1] - _LX824_SERVO_CENTER[1]) <= 4.0:
                profile = "lx824-240"
            else:
                profile = None
        else:
            profile = None
        if profile != self._calibration_profile:
            self._stable.clear()
            self._last_time = None
            self._baseline_ready = False
            self._baseline_residual = None
            self._last_valid = None
            self._calibration_profile = profile
        self._calibration_valid = profile is not None
        if not self._calibration_valid:
            return self._keep(
                _base_result(
                    "uncalibrated",
                    available=False,
                    calibrated=False,
                    reason="舵机中位或方向与冻结名义模型标定不一致",
                )
            )
        self._elevation_rad_per_us = (
            _LX824_ELEVATION_RAD_PER_US if profile == "lx824-240" else _LEGACY_ELEVATION_RAD_PER_US
        )

        time_s = values["time_s"]
        if self._last_time is None:
            dt = self.tuning.nominal_dt_s
        else:
            dt = time_s - self._last_time
            if dt <= 0:
                self._stable.clear()
                return self._keep(
                    _base_result(
                        "unavailable",
                        available=False,
                        calibrated=True,
                        reason="观测时间未单调递增",
                    )
                )
            if dt > self.tuning.max_dt_s:
                self._stable.clear()
                self._last_time = time_s
                return self._keep(
                    _base_result(
                        "unavailable",
                        available=False,
                        calibrated=True,
                        reason="观测间隔过大，不能确认准静态连续性",
                        baseline_ready=self._baseline_ready,
                    )
                )
        self._last_time = time_s

        pwm_az = values["pwm_azimuth_us"]
        pwm_el = values["pwm_elevation_us"]
        throttle = values["throttle_pct"]
        if not 0.0 <= throttle <= 100.0 or not (0.0 <= pwm_az <= 2500.0 and 0.0 <= pwm_el <= 2500.0):
            self._stable.clear()
            return self._keep(
                _base_result(
                    "unavailable",
                    available=False,
                    calibrated=True,
                    reason="油门或 PWM 超出物理范围",
                )
            )

        commanded_thrust = NOMINAL_MAX_THRUST_N * (throttle / 100.0) ** 2
        blend = 1.0 - math.exp(-dt / NOMINAL_MOTOR_TAU_S)
        self._thrust_n += (commanded_thrust - self._thrust_n) * blend

        q_azimuth = _wrap_angle(directions[0] * (pwm_az - centers[0]) * math.pi / 1000.0)
        q_elevation = directions[1] * (pwm_el - centers[1]) * self._elevation_rad_per_us
        if not -2.4 <= q_elevation <= 1.4:
            self._stable.clear()
            return self._keep(
                _base_result(
                    "unavailable",
                    available=False,
                    calibrated=True,
                    reason="俯仰输出超出名义几何范围",
                )
            )

        torque_coefficient, nominal_com = nominal_geometry(q_azimuth, q_elevation)
        control_torque = _scale(torque_coefficient, self._thrust_n)
        tilt_x_rad = math.radians(values["est_x_deg"])
        tilt_y_rad = math.radians(values["est_y_deg"])
        tx, ty = math.tan(tilt_x_rad), math.tan(tilt_y_rad)
        norm = math.sqrt(1.0 + tx * tx + ty * ty)
        if not math.isfinite(norm) or norm <= 0.0:
            return self._keep(
                _base_result(
                    "unavailable", available=False, calibrated=True, reason="IMU 倾角无效"
                )
            )
        up = (-tx / norm, -ty / norm, 1.0 / norm)
        gravity_force = _scale(up, -NOMINAL_MOVING_MASS_KG * NOMINAL_GRAVITY)
        gravity_torque = _cross(nominal_com, gravity_force)
        residual = _add(control_torque, gravity_torque)

        current_sample = {
            "time_s": time_s,
            "residual": residual,
            "up": up,
            "tilt_x_deg": values["est_x_deg"],
            "tilt_y_deg": values["est_y_deg"],
            "gyro_mag": math.hypot(values["gyro_x_dps"], values["gyro_y_dps"]),
            "pwm_az": pwm_az,
            "pwm_el": pwm_el,
            "throttle": throttle,
            "limited": obs["limited"],
        }

        if obs["limited"]:
            return self._freeze("frozen_limited", "控制受限，冻结上一有效估计")
        if self._thrust_n < self.tuning.min_thrust_n or throttle < self.tuning.min_throttle_pct:
            return self._freeze("frozen_insufficient_thrust", "自身推力不足，暂不可观测")

        dynamic_reason = ""
        if current_sample["gyro_mag"] > self.tuning.gyro_limit_dps:
            dynamic_reason = "角速度超过准静态门限"
        if self._last_raw is not None:
            previous = self._last_raw
            if abs(current_sample["tilt_x_deg"] - previous["tilt_x_deg"]) > self.tuning.tilt_step_deg or \
                    abs(current_sample["tilt_y_deg"] - previous["tilt_y_deg"]) > self.tuning.tilt_step_deg:
                dynamic_reason = "姿态发生变化"
            if abs(pwm_az - previous["pwm_az"]) > self.tuning.pwm_step_us or \
                    abs(pwm_el - previous["pwm_el"]) > self.tuning.pwm_step_us:
                dynamic_reason = "云台指令发生变化"
            if abs(throttle - previous["throttle"]) > self.tuning.throttle_step_pct:
                dynamic_reason = "油门发生变化"
        self._last_raw = current_sample
        if dynamic_reason:
            return self._freeze("frozen_dynamic", dynamic_reason)

        self._stable.append(current_sample)
        while self._stable and time_s - self._stable[0]["time_s"] > self.tuning.window_s + 1e-9:
            self._stable.popleft()
        span = time_s - self._stable[0]["time_s"] if self._stable else 0.0
        self._last_window_s = span
        if span < self.tuning.window_s - self.tuning.nominal_dt_s * 1.5:
            return self._keep(
                _base_result(
                    "stabilizing",
                    calibrated=True,
                    reason="等待连续准静态窗口",
                    window_s=span,
                    baseline_ready=self._baseline_ready,
                    thrust_n=self._thrust_n,
                )
            )

        def range_of(key):
            return max(item[key] for item in self._stable) - min(item[key] for item in self._stable)

        if (
            range_of("tilt_x_deg") > self.tuning.tilt_range_deg
            or range_of("tilt_y_deg") > self.tuning.tilt_range_deg
            or range_of("pwm_az") > self.tuning.pwm_range_us
            or range_of("pwm_el") > self.tuning.pwm_range_us
            or range_of("throttle") > self.tuning.throttle_range_pct
            or max(item["gyro_mag"] for item in self._stable) > self.tuning.gyro_limit_dps
            or any(item["limited"] for item in self._stable)
        ):
            return self._freeze("frozen_dynamic", "窗口内姿态、云台或油门未保持准静态")

        count = len(self._stable)
        mean_residual = tuple(
            sum(item["residual"][axis] for item in self._stable) / count for axis in range(3)
        )
        mean_up = tuple(
            sum(item["up"][axis] for item in self._stable) / count for axis in range(3)
        )
        up_norm = math.sqrt(_dot(mean_up, mean_up))
        mean_up = _scale(mean_up, 1.0 / up_norm) if up_norm > 0 else (0.0, 0.0, 1.0)

        if not self._baseline_ready:
            self._baseline_residual = mean_residual
            self._baseline_ready = True
        delta = _sub(mean_residual, self._baseline_residual)
        denominator = NOMINAL_MOVING_MASS_KG * NOMINAL_GRAVITY * max(mean_up[2], 0.25)
        x_mm = delta[1] / denominator * 1000.0
        y_mm = -delta[0] / denominator * 1000.0
        if not math.isfinite(x_mm) or not math.isfinite(y_mm) or \
                abs(x_mm) > self.tuning.max_abs_mm or abs(y_mm) > self.tuning.max_abs_mm:
            return self._keep(
                _base_result(
                    "unavailable",
                    available=False,
                    calibrated=True,
                    reason="估计超出名义模型有效范围",
                    window_s=span,
                    baseline_ready=True,
                )
            )

        result = _base_result(
            "valid",
            calibrated=True,
            valid=True,
            x_mm=x_mm,
            y_mm=y_mm,
            window_s=span,
            baseline_ready=True,
            thrust_n=self._thrust_n,
            residual_change_nm=list(delta),
        )
        self._last_valid = result
        return self._keep(result)


def estimate_sequence(rows: Iterable[Mapping], estimator: CgOffsetEstimator | None = None):
    estimator = estimator or CgOffsetEstimator()
    return [estimator.update(row) for row in rows]


_DEFAULT_ESTIMATOR = CgOffsetEstimator()


def observe(observation: Mapping):
    """实时接线入口：更新模块单例，返回与 update() 相同的结果。"""
    return _DEFAULT_ESTIMATOR.update(observation)


def reset():
    """新会话、重连、模式或舵机标定变化时清空基线与历史窗口。"""
    _DEFAULT_ESTIMATOR.reset()


def status():
    """供 /api/cg-estimate/status 读取最后状态，不触发任何估算或读取真值。"""
    return dict(_DEFAULT_ESTIMATOR._last_result)
