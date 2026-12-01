#!/usr/bin/env python3
"""Isolated full-flight tuning of the fixed difficult B_prime mission.

The fault, trajectory, mass, timestep, constraint boundary, and controller
equations are fixed. Every trial retains its gains, configurations, and log.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import resource
import shutil
import subprocess
import threading
import time

import numpy as np
import yaml

from tune_full_flight import GAIN_REL, ROOT, link_assets, read_log


def save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def measure(log, dt, end=48.6):
    names, data = read_log(log)
    ix = {name: i for i, name in enumerate(names)}
    t = data[:, ix['Controller Time [s]']]
    finite = np.isfinite(data).all(axis=1)
    bad = np.flatnonzero(~finite)
    prefix = data[:bad[0]] if len(bad) else data
    if len(prefix) == 0:
        return {'complete': False, 'last_finite_time_s': 0.0}, 1e6
    v = lambda name: prefix[:, ix[name]]
    tt = v('Controller Time [s]')
    err = np.column_stack([v(f'Position {a} [m]') - v(f'User Position {a} [m]') for a in 'xyz'])
    yaw = np.rad2deg((v('Actual yaw [rad]') - v('User yaw [rad]') + np.pi) % (2*np.pi) - np.pi)
    raw = np.column_stack([v(f'Raw Thrust Motor {i} [N]') for i in range(1, 5)])
    thrust = np.column_stack([v(f'Thrust Motor {i} [N]') for i in range(1, 5)])
    sat = np.any(abs(raw-thrust) > 1e-5, axis=1)
    def segment(mask):
        if not mask.any():
            return None
        return {'samples': int(mask.sum()),
                'position_rmse_m': float(np.sqrt(np.mean(np.sum(err[mask]**2, axis=1)))),
                'axis_rmse_m': np.sqrt(np.mean(err[mask]**2, axis=0)).tolist(),
                'position_peak_m': float(np.linalg.norm(err[mask], axis=1).max()),
                'yaw_rmse_deg': float(np.sqrt(np.mean(yaw[mask]**2))),
                'yaw_peak_deg': float(abs(yaw[mask]).max()),
                'saturation_fraction': float(sat[mask].mean())}
    complete = bool(finite.all() and end-dt/2 <= t[-1] <= end+dt*1.5
                    and np.allclose(t, np.arange(1, len(t)+1)*dt, atol=1e-6, rtol=0))
    h = float(v('Barrier h [-]').min())
    s = np.column_stack([v(f'Backstepping s_{a} [rad/s]') for a in 'xyz'])
    result = {'complete': complete, 'all_finite': bool(finite.all()),
              'samples': len(t), 'last_logged_time_s': float(t[-1]),
              'first_nonfinite_time_s': float(t[bad[0]]) if len(bad) else None,
              'last_finite_time_s': float(tt[-1]), 'min_barrier_h': h,
              'max_s_rad_s': float(np.linalg.norm(s, axis=1).max()),
              'full': segment(np.ones(len(tt), dtype=bool)),
              'disturbance': segment((tt >= 14.8) & (tt < 30.8)),
              'recovery': segment((tt >= 30.8) & (tt < 42.6)),
              'landing': segment(tt >= 42.6),
              'yaw_peak_after_4s_deg': float(abs(yaw[tt >= 4]).max()) if (tt >= 4).any() else 180.0}
    acceptable = (complete and h > 0.025 and result['full']['position_peak_m'] < 0.15
                  and result['full']['yaw_peak_deg'] < 60 and result['yaw_peak_after_4s_deg'] < 20)
    result['acceptable'] = bool(acceptable)
    if not acceptable:
        return result, 10000 + (end-min(tt[-1], end))*100 + min(result['full']['position_peak_m'], 100)
    def track(seg):
        return math.hypot(seg['position_rmse_m']/0.05, seg['yaw_rmse_deg']/5)
    score = (0.4*track(result['full']) + 0.6*track(result['disturbance'])
             + 0.1*result['full']['position_peak_m']/0.1
             + 0.25*result['disturbance']['saturation_fraction'])
    return result, score


class Study:
    def __init__(self, output):
        self.output = Path(output).resolve()
        self.lock = threading.Lock()
        if not self.output.exists():
            self.output.mkdir(parents=True)
            (self.output/'trials').mkdir()
            shutil.copytree(ROOT/'config', self.output/'original_config')
            shutil.copy2(ROOT/GAIN_REL, self.output/'original_gains.json')
            shutil.copy2(ROOT/'build/acsl_sim', self.output/'acsl_sim')
            shutil.copy2(Path(__file__), self.output/'tuner_snapshot.py')
        self.count = len(list((self.output/'trials').iterdir()))
        sim = yaml.safe_load((self.output/'original_config/sim-config.yaml').read_text())
        phy = yaml.safe_load((self.output/'original_config/phy-config.yaml').read_text())
        d = sim['experiment']['thrust_square_wave_prime']
        assert d == dict(affected_motor=1, start_time=14.8, end_time=30.8,
                         low_efficiency=0.3, high_efficiency=0.8, frequency_hz=7.0)
        assert not sim['payload']['two_ball_box']
        assert not sim['debug']['sim_debug_stop'] and not sim['debug']['treat_as_rigid_body']
        assert not sim['motor_disturbances']['reduce_efficiency']
        assert sim['poly']['filename'] == 'aggressive_figure_eight1p0'
        self.dt = float(phy['solver']['StepSize'])
        self.original = json.loads((self.output/'original_gains.json').read_text())

    def run(self, gains, label, full=False, timestep=None):
        with self.lock:
            self.count += 1
            trial = self.output/'trials'/f'{self.count:04d}_{label}'
            trial.mkdir()
        work = trial/'workspace'
        work.mkdir()
        (work/'build').mkdir()
        shutil.copytree(self.output/'original_config', work/'config')
        sim = work/'config/sim-config.yaml'
        sim.write_text(re.sub(r'(?m)^  active:.*$', '  active: B_prime', sim.read_text()))
        vis = work/'config/vis-config.yaml'
        vis.write_text(re.sub(r'(?m)^  enable_vis:.*$', '  enable_vis: false', vis.read_text()))
        phy = work/'config/phy-config.yaml'
        if timestep is not None:
            phy.write_text(re.sub(r'(?m)^  StepSize:.*$', f'  StepSize: {timestep}', phy.read_text()))
        link_assets(ROOT/'chrono-assets', work/'chrono-assets', Path(*GAIN_REL.parts[1:]))
        assert gains['BACKSTEPPING']['use_constraint']
        for key in ('s_max', 'M_constraint', 'use_projection'):
            assert gains['BACKSTEPPING'][key] == self.original['BACKSTEPPING'][key]
        save(work/GAIN_REL, gains)
        save(trial/'gains.json', gains)
        env = os.environ.copy()
        env.pop('ACSL_COMPACT_LOG', None)
        if not full:
            env['ACSL_COMPACT_LOG'] = '1'
        started = time.monotonic()
        failure, metrics, code, score = None, None, None, 1e6
        try:
            with (trial/'stdout.log').open('w') as stdout:
                proc = subprocess.run([str(self.output/'acsl_sim')], cwd=work/'build', env=env,
                                      stdout=stdout, stderr=subprocess.STDOUT, timeout=120)
            code = proc.returncode
            logs = list((work/'sim-log').glob('quadm/*/*/BACKSTEPPING_GEOMETRIC/controller_log.log'))
            if len(logs) != 1:
                raise ValueError(f'Expected one log; found {len(logs)}')
            metrics, score = measure(logs[0], timestep or self.dt)
            if code:
                failure = f'Exit {code}'
                score = max(score, 10000)
            elif not metrics.get('acceptable'):
                failure = 'Incomplete, nonfinite, or tracking/barrier threshold exceeded'
        except Exception as exc:
            failure = str(exc)
        for log in (work/'sim-log').glob('quadm/*/*/BACKSTEPPING_GEOMETRIC/controller_log.log'):
            with log.open('rb') as src, gzip.open(trial/'controller_log.log.gz', 'wb', compresslevel=1) as dst:
                shutil.copyfileobj(src, dst)
            log.unlink()
        row = dict(label=label, trial=str(trial.relative_to(self.output)), score=score,
                   failure=failure, exit_code=code, metrics=metrics, full_logging=full,
                   timestep_s=timestep or self.dt, wall_seconds=time.monotonic()-started)
        save(trial/'metrics.json', row)
        with self.lock:
            with (self.output/'evaluations.jsonl').open('a') as stream:
                stream.write(json.dumps(row, allow_nan=False)+'\n')
            dist = (metrics or {}).get('disturbance') or {}
            print(f'{trial.name}: score={score:.6f}; error={failure}; '
                  f'fault_pos={dist.get("position_rmse_m")}; fault_yaw={dist.get("yaw_rmse_deg")}', flush=True)
        return row


def parameter_space():
    """Active gain families only; omit unused legacy MRAC rotational settings."""
    space = []
    for section, keys in [('TRANSLATIONAL', ['KP_translational', 'KD_translational', 'KI_translational',
                                            'KP_refmod_translational', 'KD_refmod_translational', 'KI_refmod_translational']),
                          ('ROTATIONAL', ['KP_rotational', 'KD_rotational']),
                          ('BACKSTEPPING', ['K'])]:
        for key in keys:
            for axis in range(3):
                space.append((section, key, axis, 'diagonal'))
    space.append(('BACKSTEPPING', 'kappa', None, 'scalar'))
    for group in range(3):
        space.append(('BACKSTEPPING', 'Gamma_adap', group, 'three_diagonals'))
    for key in ['Gamma_x_translational', 'Gamma_r_translational', 'Q_translational']:
        space.append(('TRANSLATIONAL', key, None, 'scale'))
    for name in ['mu', 'omega_d']:
        for kind in ['frequency', 'damping', 'output_gain']:
            space.append(('FILTERS', name, None, kind))
    for key in ['dead_zone_delta_translational', 'dead_zone_e0_translational',
                'sigma_x_translational', 'sigma_r_translational',
                'projection_x_max_x_translational', 'projection_epsilon_x_translational',
                'projection_x_max_r_translational', 'projection_epsilon_r_translational',
                'projection_x_max_Theta_rotational', 'projection_epsilon_Theta_rotational']:
        space.append(('ROBUSTIFICATION', key, None, 'scalar'))
    return space


def candidate_gains(base, vector, space):
    gains = copy.deepcopy(base)
    for (section, key, axis, kind), value in zip(space, vector):
        ratio = math.exp(float(value))
        if kind == 'diagonal':
            gains[section][key]['matrix'][axis][axis] *= ratio
        elif kind == 'three_diagonals':
            for i in range(3*axis, 3*axis+3):
                gains[section][key]['matrix'][i][i] *= ratio
        elif kind == 'scale':
            gains[section][key]['scaling_coef'] *= ratio
        elif kind == 'scalar':
            gains[section][key] *= ratio
        elif kind == 'frequency':
            gains['FILTERS']['A_filter_'+key]['matrix'][0][0] *= ratio
            gains['FILTERS']['A_filter_'+key]['matrix'][0][1] *= ratio**2
            gains['FILTERS']['C_filter_'+key]['matrix'][0][0] *= ratio**2
        elif kind == 'damping':
            gains['FILTERS']['A_filter_'+key]['matrix'][0][0] *= ratio
        elif kind == 'output_gain':
            gains['FILTERS']['C_filter_'+key]['scaling_coef'] *= ratio
    return gains


def optimize(study, workers):
    rows = json.loads((study.output/'screening.json').read_text())
    seed = min(rows, key=lambda row: row['score'])
    if seed['failure']:
        raise RuntimeError('No feasible starting gains')
    base = json.loads((study.output/seed['trial']/'gains.json').read_text())
    space = parameter_space()
    save(study.output/'search_base_gains.json', base)
    save(study.output/'search_space.json', {'parameters': space, 'log_bounds': [-math.log(4), math.log(4)],
         'fixed': '30/80 percent normalized command, 7 Hz, 14.8-30.8 s; trajectory; payload off; timestep; s_max; M_constraint; projection enabled',
         'score': '0.4*hypot(full_position_RMSE/0.05,full_yaw_RMSE/5)+0.6*hypot(fault_position_RMSE/0.05,fault_yaw_RMSE/5)+0.1*full_position_peak/0.1+0.25*fault_saturation',
         'acceptance': 'Full finite flight; h>0.025; position peak<0.15 m; yaw peak<60 degrees and <20 degrees after 4 s',
         'binary_sha256': hashlib.sha256((study.output/'acsl_sim').read_bytes()).hexdigest()})
    vector = np.zeros(len(space))
    best = {**seed, 'vector': vector.tolist()}
    cache = {tuple(vector): best}
    def evaluate(item):
        v, label = item
        v = np.clip(v, -math.log(4), math.log(4))
        key = tuple(np.round(v, 9))
        if key in cache:
            return cache[key]
        row = study.run(candidate_gains(base, v, space), label)
        row['vector'] = v.tolist()
        cache[key] = row
        return row
    history = []
    with ThreadPoolExecutor(max_workers=workers) as pool:
        # Screen every active parameter in both directions, then refine the
        # influential coordinates around the best measured candidate.
        active_axes = list(range(len(space)))
        for stage, step in enumerate([0.40, 0.20, 0.08]):
            origin = np.asarray(best['vector'])
            before = best['score']
            candidates = []
            for axis in active_axes:
                for direction in [-1, 1]:
                    v = origin.copy()
                    v[axis] += direction*step
                    candidates.append((v, f's{stage}_p{axis}_{"plus" if direction > 0 else "minus"}'))
            results = list(pool.map(evaluate, candidates))
            combined = origin.copy()
            useful = []
            for j, axis in enumerate(active_axes):
                winner = min(results[2*j:2*j+2], key=lambda row: row['score'])
                if winner['score'] < before*0.999:
                    combined[axis] = winner['vector'][axis]
                    useful.append((winner['score'], axis))
            results.append(evaluate((combined, f's{stage}_combined')))
            best = min([best]+results, key=lambda row: row['score'])
            # Keep the twelve most helpful axes for local refinement.
            if useful:
                active_axes = [axis for _, axis in sorted(useful)[:12]]
            else:
                break
            history.append({'stage': stage, 'step': step, 'before': before,
                            'best': best['score'], 'refine_axes': active_axes})
            save(study.output/'best.json', best)
            save(study.output/'best_gains.json', candidate_gains(base, best['vector'], space))
            save(study.output/'search_progress.json', history)
            print(f'STAGE {stage} DONE: best={best["score"]:.6f}', flush=True)
    save(study.output/'selected_gains.json', candidate_gains(base, best['vector'], space))
    validation = study.run(candidate_gains(base, best['vector'], space), 'validation_full', full=True)
    if validation['failure'] or abs(validation['score']-best['score']) > 1e-5:
        raise RuntimeError('Independent full-log validation did not agree')
    save(study.output/'summary.json', {'baseline': rows[0], 'seed': seed, 'selected': best,
                                      'validation': validation, 'history': history})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--optimize', action='store_true')
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    study = Study(ROOT/args.out)
    if args.optimize:
        optimize(study, args.workers)
        return
    seeds = [(study.original, 'current'),
             (json.loads((ROOT/'experiments/active_dither_tuning/original_gains.json').read_text()), 'september_original'),
             (json.loads((ROOT/'experiments/active_dither_tuning/best_gains.json').read_text()), 'september_tuned')]
    with ThreadPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(lambda item: study.run(*item), seeds))
    save(study.output/'screening.json', rows)


if __name__ == '__main__':
    main()
