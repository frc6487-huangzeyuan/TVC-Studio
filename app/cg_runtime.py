"""重心偏移实时估计的观测白名单与运行适配。

估算器只接收机载可观测/自身命令量。配重舵机指令、仿真质心真值、注入偏移和
姿态真值在这里被显式排除，不进入 app.cg_estimator。
"""
from __future__ import annotations

import math
import numbers


OBSERVATION_FIELDS = (
    'time_s', 'est_x_deg', 'est_y_deg', 'gyro_x_dps', 'gyro_y_dps',
    'throttle_pct', 'pwm_azimuth_us', 'pwm_elevation_us',
    'servo_center_azimuth_us', 'servo_center_elevation_us',
    'servo_direction_azimuth', 'servo_direction_elevation', 'limited',
)


def _number(value):
    return float(value) if isinstance(value, numbers.Real) and not isinstance(value, bool) and math.isfinite(float(value)) else None


def _vector(value, length):
    return list(value[:length]) if isinstance(value, (list, tuple)) and len(value) >= length else None


def unavailable(reason, *, available=True, state='unavailable'):
    return {
        'available': available, 'calibrated': False, 'valid': False,
        'frozen': False, 'state': state, 'reason': reason,
        'x_mm': None, 'y_mm': None, 'window_s': None,
        'source': 'studio_observation_adapter',
    }


def normalize_result(result):
    """只保留面板协议字段，避免把估算器内部大数组写入每帧遥测。"""
    if not isinstance(result, dict):
        return unavailable('估算器未返回有效结果')
    out = {}
    for key in ('available', 'calibrated', 'valid', 'frozen', 'limited'):
        if key in result:
            out[key] = bool(result[key])
    for key in ('x_mm', 'y_mm', 'window_s'):
        out[key] = _number(result.get(key))
    for key in ('state', 'reason', 'detail', 'updated_at', 'source'):
        value = result.get(key)
        if isinstance(value, str) and value:
            out[key] = value
    out.setdefault('available', True)
    out.setdefault('calibrated', False)
    out.setdefault('valid', False)
    out.setdefault('frozen', False)
    out.setdefault('state', 'valid' if out['valid'] else 'unavailable')
    out.setdefault('reason', '')
    out.setdefault('x_mm', None)
    out.setdefault('y_mm', None)
    out.setdefault('window_s', None)
    if not out['valid'] and out['x_mm'] is None and out['y_mm'] is None and '估算器' not in out['reason']:
        out['reason'] = out['reason'] or {
            'calibrating': '正在等待首个近静态稳态基线',
            'frozen_dynamic': '姿态或控制指令处于动态过程，冻结最近有效值',
            'frozen_limited': '控制输出受限，冻结最近有效值',
            'frozen_insufficient_thrust': '自身推力低于可观测门限，冻结最近有效值',
            'uncalibrated': '名义模型或舵机标定不匹配',
        }.get(out['state'], '当前观测不足')
    return out


def sil_observation(packet, firmware_state):
    """从完整固件 SIL 帧提取估算器允许观测，不读取 packet 的真值字段。"""
    gyro = _vector(packet.get('gyro'), 2)
    pwm = _vector(packet.get('pwm'), 2)
    if gyro is None or pwm is None:
        return None, '姿态估计或物理 PWM 缺失'
    center = _vector(firmware_state.get('servo_center_us'), 2)
    direction = _vector(firmware_state.get('servo_direction'), 2)
    if center is None or direction is None:
        return None, '固件遥测未提供舵机中位与方向标定'
    observation = {
        'time_s': _number(packet.get('time')),
        'est_x_deg': _number(packet.get('est_x')),
        'est_y_deg': _number(packet.get('est_y')),
        'gyro_x_dps': _number(gyro[0]),
        'gyro_y_dps': _number(gyro[1]),
        'throttle_pct': _number(packet.get('throttle')),
        'pwm_azimuth_us': _number(pwm[0]),
        'pwm_elevation_us': _number(pwm[1]),
        'servo_center_azimuth_us': _number(center[0]),
        'servo_center_elevation_us': _number(center[1]),
        'servo_direction_azimuth': _number(direction[0]),
        'servo_direction_elevation': _number(direction[1]),
        'limited': bool(packet.get('limited')),
    }
    if any(value is None for value in observation.values() if not isinstance(value, bool)):
        return None, 'SIL 观测字段不完整'
    return observation, ''


def real_observation(packet):
    """从协议 10 真实遥测提取观测；配重舵机字段和世界姿态矩阵均不传入。"""
    if not isinstance(packet, dict) or packet.get('type') != 'telemetry':
        return None, '等待飞控遥测'
    world = packet.get('world') if isinstance(packet.get('world'), dict) else {}
    control = packet.get('control') if isinstance(packet.get('control'), dict) else {}
    outputs = packet.get('outputs') if isinstance(packet.get('outputs'), dict) else {}
    if not world.get('valid') or not control.get('tilt_valid'):
        return None, 'IMU 世界参考或姿态估计尚未就绪'
    if packet.get('operating_mode') != 'ATTITUDE' or not control.get('auto_enabled') or not outputs.get('servo_enabled'):
        return None, '等待姿态自动控制运行后再估计重心偏移'
    gyro = _vector(world.get('gyro_body_dps'), 2)
    pwm = _vector(outputs.get('servo_pwm_us'), 2)
    error = _vector(control.get('error_deg'), 2)
    if gyro is None or pwm is None or error is None:
        return None, '真实遥测缺少 IMU、姿态估计或舵机 PWM'
    calibration = control.get('servo_calibration') if isinstance(control.get('servo_calibration'), dict) else {}
    travel = control.get('servo_travel') if isinstance(control.get('servo_travel'), dict) else {}
    effective = travel.get('effective_us') if isinstance(travel.get('effective_us'), list) else []
    output_ranges = outputs.get('servo_output_range_deg')
    lx824_pitch = (
        isinstance(output_ranges, list)
        and len(output_ranges) == 2
        and output_ranges[1] == 240
    )
    centers = []
    for axis in range(2):
        row = effective[axis] if axis < len(effective) and isinstance(effective[axis], list) else []
        center = _number(row[1]) if len(row) >= 3 else None
        if center is None:
            angle = _number(calibration.get('azimuth_deg' if axis == 0 else 'elevation_deg'))
            if angle is not None:
                span = 360.0 if axis == 0 else (240.0 if lx824_pitch else 270.0)
                center = float(round(500.0 + angle * 2000.0 / span))
        if center is None:
            return None, '飞控遥测未提供舵机中位标定'
        centers.append(center)
    direction = [
        -1.0 if calibration.get('azimuth_reversed') else 1.0,
        -1.0 if calibration.get('elevation_reversed') else 1.0,
    ]
    throttle = 0.0
    if outputs.get('esc_armed'):
        esc = _number(outputs.get('esc_us'))
        stop = _number(outputs.get('esc_stop_us'))
        low = _number(outputs.get('esc_min_us'))
        high = _number(outputs.get('esc_max_us'))
        if not outputs.get('esc_configured') or esc is None or stop is None or low is None or high is None or high <= stop:
            return None, '飞控遥测缺少实际 ESC 停止/量程脉宽，不能换算油门百分比'
        if not (low <= esc <= high):
            return None, '实际 ESC 输出脉宽超出飞控报告的量程'
        throttle = max(0.0, min(100.0, 100.0 * (esc - stop) / (high - stop)))
    pid = control.get('pid') if isinstance(control.get('pid'), dict) else {}
    observation = {
        'time_s': _number(packet.get('t_us', 0) / 1e6 if isinstance(packet.get('t_us'), (int, float)) else None),
        'est_x_deg': _number(error[1]),
        'est_y_deg': _number(error[0]),
        'gyro_x_dps': _number(gyro[0]),
        'gyro_y_dps': _number(gyro[1]),
        'throttle_pct': throttle,
        'pwm_azimuth_us': _number(pwm[0]),
        'pwm_elevation_us': _number(pwm[1]),
        'servo_center_azimuth_us': centers[0],
        'servo_center_elevation_us': centers[1],
        'servo_direction_azimuth': direction[0],
        'servo_direction_elevation': direction[1],
        'limited': bool(pid.get('limited', control.get('limited', False))),
    }
    if any(value is None for value in observation.values() if not isinstance(value, bool)):
        return None, '真实遥测数值不完整'
    return observation, ''


class CgObservationStream:
    """一个仿真/设备会话对应一个估算器实例。"""
    def __init__(self):
        self.estimator = None
        self.last = unavailable('估算器尚未初始化')
        self.error = ''
        try:
            from .cg_estimator import CgOffsetEstimator
            self.estimator = CgOffsetEstimator()
            initial = getattr(self.estimator, '_last_result', None)
            if isinstance(initial, dict):
                self.last = normalize_result(initial)
        except Exception as exc:  # 保留明确原因，旧环境无需崩溃。
            self.error = f'估算核心不可用：{exc}'
            self.last = unavailable(self.error, available=False)

    def observe(self, observation, reason=''):
        if self.estimator is None:
            return self.last
        if observation is None:
            previous = self.last
            result = dict(previous)
            result.update({
                'valid': False, 'frozen': bool(previous.get('valid')),
                'available': True, 'reason': reason or previous.get('reason', '观测缺失'),
            })
            return normalize_result(result)
        try:
            result = normalize_result(self.estimator.update(observation))
            self.last = result
            return result
        except Exception as exc:
            self.error = f'重心估算失败：{exc}'
            result = unavailable(self.error, available=False)
            self.last = result
            return result

    def reset(self):
        if self.estimator is not None:
            reset = getattr(self.estimator, 'reset', None)
            if callable(reset):
                reset()
        self.last = unavailable('等待新会话遥测', state='calibrating')


def module_status():
    try:
        from . import cg_estimator
    except Exception as exc:
        return unavailable(f'缺少估算模块：{exc}', available=False)
    status = getattr(cg_estimator, 'status', None)
    if callable(status):
        try:
            return normalize_result(status())
        except Exception as exc:
            return unavailable(f'读取估算状态失败：{exc}', available=False)
    return unavailable('估算模块尚未返回实时状态')
