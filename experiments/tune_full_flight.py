#!/usr/bin/env python3
"""Tune the active constrained mission in isolated runs; retain every trial.

Does not modify live gains/configuration. All trials run the complete trajectory.
Only feedback/adaptation gains vary: the mission, filters, projection settings,
constraint boundary, and timestep are fixed. Requires numpy and PyYAML.
"""
import argparse
import concurrent.futures
import copy
import csv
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

ROOT = Path(__file__).resolve().parents[1]
GAIN_REL = Path('chrono-assets/parameters/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json')
SPACE = []
for section, keys in [('TRANSLATIONAL', ['KP_translational', 'KD_translational', 'KI_translational']),
                      ('ROTATIONAL', ['KP_rotational', 'KD_rotational']),
                      ('BACKSTEPPING', ['K'])]:
    for key in keys:
        for axis in range(3):
            SPACE.append((section, key, axis, 0.25, 4.0))
SPACE += [('BACKSTEPPING', 'kappa', None, 0.4, 2.4),
          ('BACKSTEPPING', 'Gamma_adap', None, 0.02, 20.0)]


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def gains_for(base, vector):
    result = copy.deepcopy(base)
    for (section, key, axis, _, _), value in zip(SPACE, vector):
        multiplier = math.exp(float(value))
        if key == 'kappa':
            result[section][key] *= multiplier
        elif axis is None:
            result[section][key]['scaling_coef'] *= multiplier
        else:
            result[section][key]['matrix'][axis][axis] *= multiplier
    return result


def read_log(path):
    rows, header = [], None
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt') as stream:
        for line in stream:
            pieces = line.split('] , ', 1)
            if len(pieces) != 2:
                continue
            payload = pieces[1].strip().strip(',').strip()
            if header is None:
                header = [v.strip() for v in payload.split(',')]
            else:
                row = np.fromstring(payload, sep=',')
                if len(row) != len(header):
                    raise ValueError('Incomplete controller log row')
                rows.append(row)
    if not rows:
        raise ValueError('No controller samples')
    return header, np.asarray(rows)


def metrics_for(path, end_time, dt, window):
    header, data = read_log(path)
    index = {key: i for i, key in enumerate(header)}
    time_s = data[:, index['Controller Time [s]']]
    if not np.isfinite(data).all():
        raise ValueError('Non-finite controller log')
    expected = round(end_time / dt)
    if len(time_s) != expected or abs(time_s[-1] - end_time) > dt * 0.1:
        raise ValueError(f'Incomplete flight: {len(time_s)}/{expected} samples, t={time_s[-1]}')
    if not np.allclose(time_s, np.arange(1, expected + 1) * dt, atol=1e-6, rtol=0):
        raise ValueError('Missing or repeated controller timestamps')
    err = np.column_stack([data[:, index[f'Position {a} [m]']] - data[:, index[f'User Position {a} [m]']]
                           for a in 'xyz'])
    yaw = data[:, index['Actual yaw [rad]']] - data[:, index['User yaw [rad]']]
    yaw = np.degrees((yaw + np.pi) % (2 * np.pi) - np.pi)
    s = np.column_stack([data[:, index[f'Backstepping s_{a} [rad/s]']] for a in 'xyz'])
    raw = np.column_stack([data[:, index[f'Raw Thrust Motor {i} [N]']] for i in range(1, 5)])
    thrust = np.column_stack([data[:, index[f'Thrust Motor {i} [N]']] for i in range(1, 5)])
    saturated = np.any(np.abs(raw - thrust) > 1e-5, axis=1)
    def segment(mask):
        return dict(samples=int(mask.sum()),
                    position_rmse_m=float(np.sqrt(np.mean(np.sum(err[mask]**2, axis=1)))),
                    axis_rmse_m=np.sqrt(np.mean(err[mask]**2, axis=0)).tolist(),
                    position_peak_m=float(np.max(np.linalg.norm(err[mask], axis=1))),
                    yaw_rmse_deg=float(np.sqrt(np.mean(yaw[mask]**2))),
                    yaw_peak_deg=float(np.max(np.abs(yaw[mask]))),
                    saturation_fraction=float(np.mean(saturated[mask])))
    minimum_h = float(data[:, index['Barrier h [-]']].min())
    result = dict(samples=len(time_s), end_time_s=float(time_s[-1]), all_finite=True,
                  min_barrier_h=minimum_h, max_s_rad_s=float(np.linalg.norm(s, axis=1).max()),
                  full=segment(np.ones(len(time_s), dtype=bool)),
                  disturbance=segment((time_s >= window[0]) & (time_s < window[1])),
                  takeoff=segment(time_s < 8),
                  recovery=segment((time_s >= window[1]) & (time_s < end_time - 6)),
                  landing=segment(time_s >= end_time - 6))
    if minimum_h <= 0.025:
        raise ValueError(f'Insufficient barrier margin: {minimum_h}')
    if (result['full']['position_peak_m'] > 0.15 or result['full']['yaw_peak_deg'] > 60
            or float(np.max(np.abs(yaw[time_s >= 4]))) > 20):
        raise ValueError('Excessive peak tracking error')
    return result


def objective(metrics):
    def tracking(segment):
        return math.hypot(segment['position_rmse_m'] / 0.05, segment['yaw_rmse_deg'] / 5.0)
    return (0.5 * tracking(metrics['full']) + 0.5 * tracking(metrics['disturbance'])
            + 0.05 * metrics['full']['position_peak_m'] / 0.1
            + 0.5 * metrics['full']['saturation_fraction'])


def link_assets(source, destination, gain_tail):
    """Share read-only assets, giving each trial its own writable gains file."""
    destination.mkdir()
    for child in source.iterdir():
        target = destination / child.name
        if child.name != gain_tail.parts[0]:
            target.symlink_to(child.resolve(), target_is_directory=child.is_dir())
        elif len(gain_tail.parts) == 1:
            shutil.copy2(child, target)
        else:
            link_assets(child, target, Path(*gain_tail.parts[1:]))


class Study:
    def __init__(self, output, seed, workers):
        self.output = output
        output.mkdir(parents=True, exist_ok=False)
        (output / 'trials').mkdir()
        shutil.copytree(ROOT / 'config', output / 'original_config')
        shutil.copy2(ROOT / GAIN_REL, output / 'original_gains.json')
        shutil.copy2(ROOT / 'build/acsl_sim', output / 'acsl_sim')
        shutil.copy2(Path(__file__), output / 'tuner_snapshot.py')
        self.base = json.loads((output / 'original_gains.json').read_text())
        sim = yaml.safe_load((output / 'original_config/sim-config.yaml').read_text())
        phy = yaml.safe_load((output / 'original_config/phy-config.yaml').read_text())
        assert self.base['BACKSTEPPING']['use_constraint'] is True
        assert sim['experiment']['active'] == 'B_prime'
        assert not sim['debug']['sim_debug_stop'] and sim['poly']['enabled']
        assert not sim['payload']['two_ball_box']
        trajectory = ROOT / f"chrono-assets/trajectories/minjerkpoly/{sim['poly']['filename']}.json"
        shutil.copy2(trajectory, output / 'trajectory.json')
        traj = json.loads(trajectory.read_text())
        self.end_time = traj['waypoint_times'][-1] + traj['hover_time']['seconds'] + 6
        self.dt = float(phy['solver']['StepSize'])
        disturbance = sim['experiment']['thrust_square_wave_prime']
        self.window = (disturbance['start_time'], disturbance['end_time'])
        self.lock = threading.Lock()
        self.cache = {}
        self.rows = []
        self.best = None
        self.baseline = None
        self.count = 0
        self.started = time.monotonic()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=workers)
        self.rng = np.random.default_rng(seed)
        self.low = np.log([s[3] for s in SPACE])
        self.high = np.log([s[4] for s in SPACE])
        dump(output / 'metadata.json', dict(seed=seed, workers=workers, space=SPACE,
             end_time_s=self.end_time, timestep_s=self.dt, disturbance_window_s=self.window,
             binary_sha256=hashlib.sha256((output / 'acsl_sim').read_bytes()).hexdigest(),
             original_gains_sha256=hashlib.sha256((output / 'original_gains.json').read_bytes()).hexdigest(),
             objective='0.5*hypot(full_position_RMSE/0.05,full_yaw_RMSE_deg/5) + '
                       '0.5*hypot(disturbance_position_RMSE/0.05,disturbance_yaw_RMSE_deg/5) + '
                       '0.05*full_position_peak/0.1 + 0.5*full_motor_saturation_fraction',
             rejection='Nonzero exit, timeout, incomplete timestamps, nonfinite logged values, '
                       'h<=0.025, position peak>0.15m, yaw peak>60deg (20deg after t=4s); candidates also may not '
                       'regress either full or disturbance position/yaw RMSE over original gains.',
             fixed='Trajectory, disturbance, physical payload disabled, dt, constraint/projection settings, '
                   'reference model, filters, translational adaptation, all controller equations.',
             logging='All search trials: complete compact controller logs, gzip compressed. '
                     'Baseline and final validation: full controller logs.',
             scope='Bounded numerical search for this mission; no claim of global optimality.'))

    def evaluate(self, vector, label='search', full=False, force=False):
        vector = np.clip(np.asarray(vector, dtype=float), self.low, self.high)
        key = tuple(np.round(vector, 9))
        with self.lock:
            if key in self.cache and not force:
                return self.cache[key]
            self.count += 1
            number = self.count
        trial = self.output / 'trials' / f'{number:04d}_{label}'
        trial.mkdir()
        work = trial / 'workspace'
        work.mkdir()
        (work / 'build').mkdir()
        shutil.copytree(self.output / 'original_config', work / 'config')
        vis = work / 'config/vis-config.yaml'
        vis.write_text(re.sub(r'(?m)^  enable_vis:.*$', '  enable_vis: false', vis.read_text(), count=1))
        link_assets(ROOT / 'chrono-assets', work / 'chrono-assets', Path(*GAIN_REL.parts[1:]))
        gains = gains_for(self.base, vector)
        dump(trial / 'gains.json', gains)
        dump(work / GAIN_REL, gains)
        env = os.environ.copy()
        env.pop('ACSL_COMPACT_LOG', None)
        if not full:
            env['ACSL_COMPACT_LOG'] = '1'
        started = time.monotonic()
        failure, metrics, code = None, None, None
        try:
            with (trial / 'stdout.log').open('w') as output:
                proc = subprocess.run([str(self.output / 'acsl_sim')], cwd=work / 'build', env=env,
                                      stdout=output, stderr=subprocess.STDOUT, timeout=60)
                code = proc.returncode
            logs = list((work / 'sim-log').glob('quadm/*/*/BACKSTEPPING_GEOMETRIC/controller_log.log'))
            if len(logs) != 1:
                raise ValueError(f'Expected one controller log, found {len(logs)}')
            log = logs[0]
            if code != 0:
                raise ValueError(f'Exit {code}')
            metrics = metrics_for(log, self.end_time, self.dt, self.window)
            if self.baseline is not None:
                for segment in ('full', 'disturbance'):
                    for metric in ('position_rmse_m', 'yaw_rmse_deg'):
                        if metrics[segment][metric] > self.baseline['metrics'][segment][metric] * 1.002:
                            raise ValueError(f'Regression versus baseline: {segment}/{metric}')
            score = objective(metrics)
        except Exception as error:
            failure = str(error)
            score = 1e6
        # Keep every emitted log and config, including failed trials. Compress only
        # the large controller log; no trial is discarded after scoring.
        for log in (work / 'sim-log').glob('quadm/*/*/BACKSTEPPING_GEOMETRIC/controller_log.log'):
            with log.open('rb') as src, gzip.open(trial / 'controller_log.log.gz', 'wb', compresslevel=1) as dst:
                shutil.copyfileobj(src, dst)
            log.unlink()
        row = dict(evaluation=number, label=label, vector=vector.tolist(), objective=score,
                   failure=failure, exit_code=code, metrics=metrics,
                   wall_seconds=time.monotonic()-started,
                   directory=str(trial.relative_to(self.output)), full_logging=full)
        dump(trial / 'metrics.json', row)
        with self.lock:
            self.rows.append(row)
            self.cache[key] = row
            with (self.output / 'evaluations.jsonl').open('a') as stream:
                stream.write(json.dumps(row, allow_nan=False) + '\n')
            if failure is None and (self.best is None or score < self.best['objective']):
                self.best = row
                dump(self.output / 'best.json', row)
                dump(self.output / 'best_gains.json', gains)
                m = metrics
                print(f"BEST {number}: score={score:.6f}; full pos={m['full']['position_rmse_m']:.6f}m "
                      f"yaw={m['full']['yaw_rmse_deg']:.3f}deg; disturbance pos="
                      f"{m['disturbance']['position_rmse_m']:.6f}m yaw="
                      f"{m['disturbance']['yaw_rmse_deg']:.3f}deg", flush=True)
        return row

    def batch(self, candidates):
        return list(self.pool.map(self.evaluate, candidates))

    def optimize(self):
        self.baseline = self.evaluate(np.zeros(len(SPACE)), 'baseline', full=True)
        dump(self.output / 'baseline.json', self.baseline)
        if self.baseline['failure']:
            raise RuntimeError('Baseline failed: ' + self.baseline['failure'])
        # Two independent broad searches plus perturbations around the current best.
        for generation in range(4):
            center = np.asarray(self.best['vector'])
            candidates = []
            for i in range(12):
                candidate = center.copy() if i < 8 else np.zeros(len(SPACE))
                axes = self.rng.choice(len(SPACE), size=5, replace=False)
                candidate[axes] += self.rng.normal(0, 0.45 if generation < 2 else 0.22, len(axes))
                candidates.append(np.clip(candidate, self.low, self.high))
            self.batch(candidates)
            print(f'EXPLORATION {generation+1}/4, trials={self.count}, best={self.best["objective"]:.6f}', flush=True)
        history = []
        for step in (0.40, 0.18, 0.07, 0.025):
            for sweep in range(5):
                center = np.asarray(self.best['vector'])
                before = self.best['objective']
                candidates = []
                for axis in range(len(SPACE)):
                    for direction in (-1, 1):
                        candidate = center.copy()
                        candidate[axis] += direction * step
                        candidates.append(np.clip(candidate, self.low, self.high))
                rows = self.batch(candidates)
                combined = center.copy()
                for axis in range(len(SPACE)):
                    winner = min(rows[2*axis:2*axis+2], key=lambda r: r['objective'])
                    if winner['objective'] < before * 0.998:
                        combined[axis] = winner['vector'][axis]
                self.evaluate(combined, 'combined')
                improvement = (before - self.best['objective']) / before
                history.append(dict(step=step, sweep=sweep+1, trials=self.count,
                                    improvement_fraction=improvement, best=self.best['objective']))
                dump(self.output / 'search_progress.json', history)
                print(f'COORD step={step} sweep={sweep+1}, trials={self.count}, '
                      f'best={self.best["objective"]:.6f}, improvement={100*improvement:.3f}%', flush=True)
                if improvement < 0.002:
                    break
        selected = copy.deepcopy(self.best)
        # Full logging independently validates every internal logged quantity.
        validation = self.evaluate(selected['vector'], 'validation_full', full=True, force=True)
        if validation['failure']:
            raise RuntimeError('Full validation failed: ' + validation['failure'])
        if abs(validation['objective'] - selected['objective']) > 1e-4:
            raise RuntimeError('Compact/full validation metrics disagree')
        dump(self.output / 'selected_gains.json', gains_for(self.base, selected['vector']))
        dump(self.output / 'summary.json', dict(baseline=self.baseline, selected=selected,
             validation=validation, trials=self.count,
             successful_trials=sum(r['failure'] is None for r in self.rows),
             elapsed_seconds=time.monotonic()-self.started,
             fine_coordinate_plateau=history[-1]['improvement_fraction'] < 0.002,
             objective_improvement_percent=100*(1-validation['objective']/self.baseline['objective'])))
        fields = ['evaluation', 'label', 'objective', 'failure', 'exit_code', 'wall_seconds',
                  'full_position_rmse_m', 'full_yaw_rmse_deg', 'disturbance_position_rmse_m',
                  'disturbance_yaw_rmse_deg', 'min_barrier_h', 'directory']
        with (self.output / 'evaluations.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for row in sorted(self.rows, key=lambda r: r['evaluation']):
                item = {k: row.get(k) for k in fields}
                if row['metrics']:
                    for segment in ('full', 'disturbance'):
                        for metric in ('position_rmse_m', 'yaw_rmse_deg'):
                            item[segment+'_'+metric] = row['metrics'][segment][metric]
                    item['min_barrier_h'] = row['metrics']['min_barrier_h']
                writer.writerow(item)
        print(f'COMPLETE {self.count} trials; output={self.output}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--seed', type=int, default=20261130)
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    study = Study((ROOT / args.out).resolve(), args.seed, args.workers)
    try:
        study.optimize()
    finally:
        study.pool.shutdown(wait=True)


if __name__ == '__main__':
    main()
