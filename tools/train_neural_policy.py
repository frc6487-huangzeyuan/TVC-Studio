"""Train a per-tick PPO policy against the Studio MuJoCo + firmware SIL plant."""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path
from time import strftime
from uuid import uuid4

import gymnasium as gym
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app.compiler import build_is_current, current_project
from app.neural_policy import ACTION_SIZE, OBS_SIZE, POLICIES, Policy, control_config, rollout_process
from app.simulation import ROOT, Experiment
from app.tuning import TuningRequest, scenarios


class BenchEnv(gym.Env):
    observation_space = gym.spaces.Box(-4., 4., (OBS_SIZE,), dtype=np.float32)
    action_space = gym.spaces.Box(-1., 1., (ACTION_SIZE,), dtype=np.float32)

    def __init__(self, config, build, cases, mode):
        self.config = config
        self.build = build
        self.cases = cases
        self.mode = mode
        self.context = mp.get_context('spawn')
        self.worker = self.pipe = None

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.close()
        case = options['case'] if options else self.cases[int(self.np_random.integers(len(self.cases)))]
        cfg = self.config.model_dump() | {key: case[key] for key in (
            'initial_x_deg', 'initial_y_deg', 'initial_azimuth_deg', 'initial_elevation_deg', 'seed')}
        disturbance = [{'start_s': case['disturbance_start_s'], 'duration_s': case['disturbance_duration_s'],
                        'x_nm': case['disturbance_x_nm'], 'y_nm': case['disturbance_y_nm']}]
        self.pipe, child = self.context.Pipe()
        self.worker = self.context.Process(target=rollout_process, args=(cfg, self.build, disturbance, self.mode, child))
        self.worker.start()
        child.close()
        kind, self.frame = self.receive()
        if kind != 'step':
            raise RuntimeError(self.frame['message'])
        return self.frame['observation'], {}

    def receive(self):
        if not self.pipe.poll(60):
            raise RuntimeError('仿真控制步等待超过 60 秒。')
        kind, payload = self.pipe.recv()
        if kind == 'error' or (kind == 'done' and payload['status'] == 'error'):
            raise RuntimeError(payload if kind == 'error' else payload['message'])
        return kind, payload

    def step(self, action):
        self.pipe.send(action)
        kind, payload = self.receive()
        done = kind == 'done'
        final = payload.get('policy_final', self.frame) if done else payload
        obs = np.asarray(final['observation'], dtype=np.float32)
        delta = (np.asarray(final['applied']) - self.frame['applied']) / np.array([3., 3., 1.])
        fell = done and payload['status'] == 'failed'
        reward = float(np.exp(-((final['tilt_deg'] / 8) ** 2))
                       - .02 * min((final['rate_dps'] / 60) ** 2, 9)
                       - .012 * np.mean(np.square(np.clip(delta, -3, 3)))
                       - .015 * (final['applied'][2] / 100) ** 2 - .02 * np.mean(action ** 2)
                       - (20 if fell else 0))
        self.frame = final
        return obs, reward, fell, done and not fell, payload if done else {}

    def close(self):
        if self.pipe is not None:
            self.pipe.close()
            self.worker.join(timeout=1)
            if self.worker.is_alive():
                self.worker.terminate()
                self.worker.join()
            self.pipe = self.worker = None


def evaluate(cfg, build, cases, mode, policy=None):
    env = BenchEnv(cfg, build, cases, mode)
    results = []
    try:
        for case in cases:
            obs, _ = env.reset(options={'case': case})
            peak = env.frame['tilt_deg']
            tail_peak = 0.
            score = 0.
            while True:
                action = policy(obs) if policy else np.zeros(ACTION_SIZE, dtype=np.float32)
                obs, reward, failed, timeout, info = env.step(action)
                score += reward
                peak = max(peak, env.frame['tilt_deg'])
                if env.frame['time_s'] >= cfg.duration_s - 1:
                    tail_peak = max(tail_peak, env.frame['tilt_deg'])
                if failed or timeout:
                    results.append(case | {'failed': bool(failed), 'stable': not failed and tail_peak < 2,
                                           'peak_deg': peak, 'final_deg': env.frame['tilt_deg'],
                                           'tail_peak_deg': tail_peak, 'reward': score})
                    break
    finally:
        env.close()
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['residual_tapered', 'residual', 'direct'], default='residual_tapered')
    parser.add_argument('--steps', type=int, default=8192)
    parser.add_argument('--episode-s', type=float, default=8)
    parser.add_argument('--validation-s', type=float, default=15)
    parser.add_argument('--validation-cases', type=int, default=8)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--tilt-deg', type=float, default=5)
    parser.add_argument('--output-id', default=None)
    args = parser.parse_args()
    if args.steps < 256:
        parser.error('--steps 至少为 256')

    import torch
    from stable_baselines3 import PPO
    from app.neural_policy import ID_PATTERN
    torch.set_num_threads(1)

    build = current_project()['build']
    if not build or build['adapter'] != 'tvc-sil' or not build_is_current(build):
        raise SystemExit('请在 TVC Studio 中先编译完整飞控 SIL。')
    settings = ROOT / 'work' / 'studio_settings.json'
    cfg = Experiment.model_validate_json(settings.read_text(encoding='utf-8')) if settings.exists() else Experiment()
    cfg = Experiment(**(cfg.model_dump() | {'realtime': False, 'duration_s': args.episode_s,
                                            'use_truth': False, 'neural_policy_id': None}))
    range_deg = (-args.tilt_deg, args.tilt_deg)
    bounds = {k: (0., 10. if k.startswith('kp') else 2.) for k in ('kp_x', 'ki_x', 'kd_x', 'kp_y', 'ki_y', 'kd_y')}
    request = TuningRequest(experiment=cfg, seed=args.seed, episode_s=args.episode_s, bounds=bounds,
                            initial_x_range=range_deg, initial_y_range=range_deg,
                            validation_cases=args.validation_cases)
    policy_id = args.output_id or f'{strftime("%Y%m%d-%H%M%S")}-{args.mode}-{uuid4().hex[:5]}'
    if not ID_PATTERN.fullmatch(policy_id):
        parser.error('无效 --output-id')
    folder = POLICIES / policy_id
    folder.mkdir(parents=True, exist_ok=False)
    print(f'训练 {args.mode} · {policy_id}', flush=True)

    env = BenchEnv(cfg, build, scenarios(request), args.mode)
    try:
        agent = PPO('MlpPolicy', env, n_steps=256, batch_size=64, seed=args.seed, device='cpu', verbose=1,
                    policy_kwargs={'net_arch': {'pi': [32, 32], 'vf': [32, 32]},
                                   'activation_fn': torch.nn.Tanh, 'log_std_init': -1.5})
        if args.mode.startswith('residual'):
            # 从零补偿附近开始，第一批动作只在 PID 基础上小幅探索。
            with torch.no_grad():
                agent.policy.action_net.weight.zero_()
                agent.policy.action_net.bias.zero_()
        agent.learn(total_timesteps=args.steps)
    finally:
        env.close()

    layers = [layer for layer in agent.policy.mlp_extractor.policy_net if isinstance(layer, torch.nn.Linear)]
    layers.append(agent.policy.action_net)
    model = {'format': 1, 'mode': args.mode, 'controller': build['fingerprint'], 'config': control_config(cfg),
             'layers': [{'weight': layer.weight.detach().numpy().tolist(),
                         'bias': layer.bias.detach().numpy().tolist()} for layer in layers]}
    policy = Policy(model)
    probes = np.random.default_rng(args.seed).uniform(-4, 4, (32, OBS_SIZE)).astype(np.float32)
    expected, _ = agent.predict(probes, deterministic=True)
    np.testing.assert_allclose(np.stack([policy(probe) for probe in probes]), expected, atol=1e-6)
    agent.save(folder / 'ppo.zip')
    (folder / 'policy.json').write_text(json.dumps(model, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    validation = scenarios(request, validation=True)
    holdout = Experiment(**(cfg.model_dump() | {'duration_s': max(args.episode_s, args.validation_s)}))
    baseline = evaluate(holdout, build, validation, 'baseline')
    candidate = evaluate(holdout, build, validation, args.mode, policy)

    def rank(results):
        return (sum(row['failed'] for row in results), -sum(row['stable'] for row in results),
                max(row['peak_deg'] for row in results), float(np.mean([row['final_deg'] for row in results])))

    report = {'mode': args.mode, 'controller': build['fingerprint'], 'config': model['config'],
              'request': request.model_dump(), 'steps': agent.num_timesteps, 'validation_s': holdout.duration_s,
              'baseline': baseline, 'candidate': candidate,
              'recommended': all(row['stable'] for row in candidate) and rank(candidate) < rank(baseline)}
    path = folder / 'report.json'
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    print(f'基线排序 {rank(baseline)} · 候选排序 {rank(candidate)} · 推荐 {report["recommended"]}', flush=True)
    print(path, flush=True)


if __name__ == '__main__':
    mp.freeze_support()
    main()
