"""Export the actor to a standalone C++ header and verify numerical parity."""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app.compiler import GXX
from app.neural_policy import ACTION_SIZE, OBS_SIZE, Policy


def float_literal(value):
    value = format(float(value), '.9e')
    return f'{value}f'


def array(values):
    return '{' + ', '.join(float_literal(value) for value in values.flat) + '}'


def export(policy):
    lines = ['#pragma once', '#include <algorithm>', '#include <cmath>', '', 'namespace tvc_policy {',
             f'inline constexpr int input_size = {OBS_SIZE};', f'inline constexpr int output_size = {ACTION_SIZE};',
             '// 与 Studio 的归一化观测及动作格式配套。这里只执行前向推理。']
    for index, (weight, bias) in enumerate(policy.layers):
        lines.extend([f'inline constexpr float weights_{index}[] = {array(weight)};',
                      f'inline constexpr float biases_{index}[] = {array(bias)};'])
    lines.extend(['', 'inline void infer(const float* observation, float* action) {',
                  '    float first[32], second[32];'])
    for i, (src, dst) in enumerate([('observation', 'first'), ('first', 'second'), ('second', 'action')]):
        n_out, n_in = policy.layers[i][0].shape
        transfer = 'std::tanh(value)' if i < 2 else 'std::clamp(value, -1.0f, 1.0f)'
        lines.extend([f'    for (int row = 0; row < {n_out}; ++row) {{', f'        float value = biases_{i}[row];',
                      f'        for (int column = 0; column < {n_in}; ++column) {{',
                      f'            value += weights_{i}[row * {n_in} + column] * {src}[column];',
                      '        }', f'        {dst}[row] = {transfer};', '    }'])
    return '\n'.join(lines + ['}', '} // namespace tvc_policy', ''])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    args = parser.parse_args()
    policy = Policy(json.loads(args.model.read_text(encoding='utf-8')))
    header = export(policy)
    rng = np.random.default_rng(42)
    probes = rng.uniform(-4, 4, (64, OBS_SIZE)).astype(np.float32)
    expected = np.stack([policy(probe) for probe in probes])
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        (folder / 'policy.h').write_text(header, encoding='utf-8')
        source = folder / 'probe.cpp'
        source.write_text('''#include "policy.h"
#include <iostream>
#include <iomanip>
int main() {
    float observation[tvc_policy::input_size], action[tvc_policy::output_size];
    std::cout << std::setprecision(9);
    while (std::cin >> observation[0]) {
        for (int i = 1; i < tvc_policy::input_size; ++i) std::cin >> observation[i];
        tvc_policy::infer(observation, action);
        for (float x : action) std::cout << x << ' ';
        std::cout << '\\n';
    }
}
''', encoding='utf-8')
        exe = folder / 'probe.exe'
        subprocess.run([str(GXX), '-std=c++17', '-O2', '-static', str(source), '-o', str(exe)], check=True)
        inputs = '\n'.join(' '.join(map(str, row)) for row in probes)
        output = subprocess.run([str(exe)], input=inputs, text=True, capture_output=True, check=True).stdout
    actual = np.fromstring(output, sep=' ').reshape(expected.shape)
    np.testing.assert_allclose(actual, expected, atol=2e-6)
    dest = args.model.with_name('policy_actor.h')
    dest.write_text(header, encoding='utf-8')
    print(f'64 input vectors verified; max absolute error {np.max(np.abs(actual - expected)):.3g}')
    print(dest)


if __name__ == '__main__':
    main()
