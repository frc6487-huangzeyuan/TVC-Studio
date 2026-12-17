"""Policy observations and actions shared by training and Studio inference."""
import json
import math
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
POLICIES = ROOT / 'work' / 'neural_policies'
BUNDLED_POLICIES = ROOT / 'bundled' / 'neural_policies'
OBS_SIZE = 10
ACTION_SIZE = 3
PERIOD = 0.01
ID_PATTERN = re.compile(r'[A-Za-z0-9_-]{1,64}')
CASE_FIELDS = {'neural_policy_id', 'seed', 'realtime', 'duration_s', 'initial_x_deg', 'initial_y_deg',
               'initial_azimuth_deg', 'initial_elevation_deg'}


def control_config(cfg):
    data = cfg.model_dump(mode='json', exclude=CASE_FIELDS)
    if not any(value is not None for value in (data.get('hardware_masses_g') or {}).values()):
        data.pop('hardware_masses_g', None)
    if not data.get('trim_x_deg') and not data.get('trim_y_deg'):
        data.pop('trim_x_deg', None)
        data.pop('trim_y_deg', None)
    return data


def observation(out, gyro, previous):
    azimuth = math.radians((previous[0] - 1500) * .18)
    return np.clip(np.array([out.estimated_lean_deg[0] / 30, out.estimated_lean_deg[1] / 30,
                             gyro[0] / 120, gyro[1] / 120, gyro[2] / 120,
                             math.cos(azimuth), math.sin(azimuth), (previous[1] - 1500) / 370,
                             previous[2] / 100, out.throttle_pct / 100], dtype=np.float32), -4, 4)


def command(cfg, base, previous, action, mode, servo_step, obs=None):
    action = np.asarray(action, dtype=np.float64)
    if action.shape != (ACTION_SIZE,) or not np.isfinite(action).all():
        raise ValueError('神经网络输出须为三个有限数值。')
    action = np.clip(action, -1., 1.)
    if mode == 'residual_tapered':
        # 接近竖直且转速较低时逐渐交还给原控制器，避免补偿造成静态偏差。
        tilt = 30 * np.linalg.norm(obs[:2])
        rate = 120 * np.linalg.norm(obs[2:4])
        action *= np.clip(max((tilt - 2) / 8, (rate - 5) / 25), 0., 1.)
    if mode in ('residual', 'residual_tapered'):
        base_azimuth = (base[0] - 500) * .18
        direction = math.radians(base_azimuth - 180)
        elevation = (base[1] - 1500) * .135
        x = elevation * math.cos(direction) + 3 * action[0]
        y = elevation * math.sin(direction) + 3 * action[1]
        magnitude = min(math.hypot(x, y), cfg.correction_limit_deg)
        current = (previous[0] - 500) * .18
        azimuth, correction = current, 0.
        if magnitude >= .15:
            angle = math.degrees(math.atan2(y, x)) + 180
            choices = [(angle + 180 * flip + 360 * turn, magnitude * (1 - 2 * flip))
                       for flip in range(2) for turn in range(-2, 3)
                       if 0 <= angle + 180 * flip + 360 * turn <= 360]
            azimuth, correction = min(choices, key=lambda pair: abs(pair[0] - current))
            if abs(azimuth - current) > 5:
                correction = magnitude * math.cos(math.atan2(y, x) - math.radians(current - 180))
        desired = np.array([500 + azimuth / .18, 1500 + correction / .135, base[2] + 5 * action[2]])
        if not action.any():
            desired = np.array(base, dtype=float)
    elif mode == 'direct':
        desired = np.array([1500 + 1000 * action[0], 1500 + cfg.correction_limit_deg * action[1] / .135,
                            cfg.throttle_pct * (action[2] + 1) / 2])
    else:
        raise ValueError('未知神经网络控制模式。')
    throttle_max = cfg.throttle_max_pct if cfg.throttle_mode == 'tilt_rate' else min(100, cfg.throttle_pct + 5)
    desired = np.clip(desired, [500, 1130, 0], [2500, 1870, throttle_max])
    delta = np.array([servo_step, servo_step, min(1., cfg.throttle_ramp_pct_s * PERIOD)])
    applied = np.clip(desired, previous - delta, previous + delta)
    return applied, bool(np.any(applied != desired))


class Policy:
    def __init__(self, model):
        if model['format'] != 1 or model['mode'] not in ('residual', 'residual_tapered', 'direct'):
            raise ValueError('神经网络策略格式不兼容。')
        self.mode = model['mode']
        self.layers = []
        shapes = [(32, OBS_SIZE), (32, 32), (ACTION_SIZE, 32)]
        if len(model['layers']) != len(shapes):
            raise ValueError('神经网络层数错误。')
        for layer, shape in zip(model['layers'], shapes):
            weight = np.asarray(layer['weight'], dtype=np.float32)
            bias = np.asarray(layer['bias'], dtype=np.float32)
            if weight.shape != shape or bias.shape != (shape[0],) or not np.isfinite(weight).all() or not np.isfinite(bias).all():
                raise ValueError('神经网络权重错误。')
            self.layers.append((weight, bias))

    def __call__(self, obs):
        for weight, bias in self.layers[:-1]:
            obs = np.tanh(weight @ obs + bias)
        weight, bias = self.layers[-1]
        return np.clip(weight @ obs + bias, -1, 1)


def read_policy(policy_id, cfg, build):
    if not ID_PATTERN.fullmatch(policy_id):
        raise ValueError('无效神经网络策略编号。')
    path = POLICIES / policy_id / 'policy.json'
    if not path.is_file():path = BUNDLED_POLICIES / policy_id / 'policy.json'
    model = json.loads(path.read_text(encoding='utf-8'))
    if model['controller'] != build['fingerprint'] or model['config'] != control_config(cfg):
        raise ValueError('策略与当前飞控或实验参数不一致，请恢复训练时的参数。')
    return model


def policy_list():
    result = []
    reports = {path.parent.name: path for folder in (BUNDLED_POLICIES, POLICIES)
               for path in folder.glob('*/report.json')}
    for _, path in sorted(reports.items(), reverse=True):
        report = json.loads(path.read_text(encoding='utf-8'))
        result.append({'id': path.parent.name, 'mode': report['mode'], 'controller': report['controller'],
                       'recommended': report['recommended'], 'config': report['config']})
    return result


def rollout_process(cfg, build, disturbance, mode, pipe):
    """A SIL DLL boots once per process. Pipe traffic is at the policy frequency."""
    from .simulation import experiment_steps

    class Sink:
        def put(self, packet):
            pass

    import queue
    steps = experiment_steps(cfg, build, 'neural-training', Sink(), queue.Queue(), record=False,
                             scheduled_disturbances=disturbance, action_mode=mode, stop_tilt_deg=65)
    try:
        frame = next(steps)
        while True:
            pipe.send(('step', frame))
            frame = steps.send(pipe.recv())
    except StopIteration as end:
        summary, _ = end.value
        pipe.send(('done', summary))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as error:
        pipe.send(('error', str(error)))
    finally:
        steps.close()
        pipe.close()
