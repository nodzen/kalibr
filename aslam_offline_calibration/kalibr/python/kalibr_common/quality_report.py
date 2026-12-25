"""Numerical report v1. No ROS, PDF or GUI imports."""
import json
import math
import os
import tempfile
import traceback
from statistics import median

import numpy as np


def write(path, report):
    out = tempfile.NamedTemporaryFile('w', dir=os.path.dirname(os.path.abspath(path)), delete=False)
    try:
        with out:
            json.dump(report, out, allow_nan=False, separators=(',', ':'))
        os.replace(out.name, path)
    finally:
        if os.path.exists(out.name):
            os.unlink(out.name)


def export(path, collect, *args):
    # A broken optional report must not suppress the existing YAML or TXT outputs.
    try:
        write(path, collect(*args))
    except Exception:
        traceback.print_exc()
        return False
    return True


def document(mode, status, reason, iterations):
    return dict(schema_version=1, mode=mode, cameras=[], warnings=[],
                solver=dict(status=status, reason=reason, iterations=iterations))


def failure(path, mode, reason, iterations=None):
    write(path, document(mode, 'failed', reason[:512] or 'Optimization failed', iterations))


def stats(values):
    if not values:
        return None
    return dict(mean=float(np.mean(values)), median=float(np.median(values)), std=float(np.std(values)))


def residuals(groups, warnings, sensor, points=None):
    lengths, weighted = [], []
    invalid = False
    for frame, errors in enumerate(groups):
        for error in errors:
            if error is None:
                continue
            squared = float(error.evaluateError())  # also refreshes error() at the final state
            vector = np.asarray(error.error()).ravel()
            norm = float(np.linalg.norm(vector))
            if not math.isfinite(norm):
                invalid = True
                continue
            lengths.append(norm)
            if math.isfinite(squared) and squared >= 0:
                weighted.append(math.sqrt(squared))
            if points is not None:
                points.append([float(vector[0]), float(vector[1]), frame])
    if invalid:
        warnings.append(sensor + ': исключены неконечные невязки')
    if not lengths:
        warnings.append(sensor + ': нет валидных наблюдений')
    if len(lengths) != len(weighted):
        warnings.append(sensor + ': недоступны нормированные невязки')
        weighted = []
    return dict(raw=stats(lengths), normalized=stats(weighted))


def add_camera(report, index, model, resolution, dataset, groups):
    points = []
    name = 'cam%d' % index
    metrics = residuals(groups, report['warnings'], name, points)
    cam = dict(id=name, model=model, resolution=list(map(int, resolution)),
               processed_frames=dataset.numImages(), used_frames=len({p[2] for p in points}),
               valid_points=len(points), points=points, **metrics)
    report['cameras'].append(cam)
    return cam


def camera_report(calibrator, models):
    last = getattr(calibrator, 'estimator_return_value', None)
    report = document('camera', 'unknown', 'Пакетная оценка: нет общего признака сходимости',
                      getattr(last, 'numIterations', None))
    views = sorted(calibrator.views, key=lambda view: view.timestamp)
    for i, cam in enumerate(calibrator.cameras):
        projection = cam.geometry.projection()
        add_camera(report, i, models[i], [projection.ru(), projection.rv()], cam.dataset,
                   (view.rerrs.get(i, []) for view in views))
    return report


def frame_period(times_ns):
    steps = [b - a for a, b in zip(times_ns, times_ns[1:])]
    if not steps or min(steps) <= 0:
        return None
    return median(steps) / 1e9


def bias_series(imu, dv):
    spline = dv.spline()
    times = (im.stamp.toSec() for im in imu.imuData)
    samples = [t for t in times if spline.t_min() < t < spline.t_max()]
    return [[t - samples[0]] + np.asarray(spline.evalD(t, 0)).ravel().tolist() for t in samples]


def imu_report(calibrator, result, args):
    if result.linearSolverFailure:
        status, reason = 'failed', 'Ошибка линейного решателя'
    elif max(result.iterations, result.failedIterations) >= args.max_iter:
        status, reason = 'failed', 'Достигнут предел итераций'
    elif not all(map(math.isfinite, (result.JFinal, result.dXFinal, result.dJFinal))):
        status, reason = 'failed', 'Неконечный результат оптимизации'
    else:
        status, reason = 'converged', 'Выполнено условие остановки Optimizer2'
    report = document('imucam', status, reason, result.iterations)
    chain = calibrator.CameraChain
    for i, camera in enumerate(chain.camList):
        cfg = camera.camConfig
        model = cfg.getIntrinsics()[0] + '-' + cfg.getDistortion()[0]
        cam = add_camera(report, i, model, cfg.getResolution(), camera.dataset, camera.allReprojectionErrors)
        transform = chain.getResultTrafoImuToCam(i)
        cam.update(corner_sigma_px=float(camera.cornerUncertainty),
                   T_ci=transform.T().tolist(), T_ic=transform.inverse().T().tolist(),
                   shift_s=None if args.no_time else float(chain.getResultTimeShift(i)),
                   period_s=None if args.perform_synchronization else frame_period(camera.dataset.header_times_ns))
        if cam['shift_s'] is None or cam['period_s'] is None:
            report['warnings'].append(cam['id'] + ': оценка сдвига выключена или метки времени ненадёжны')
    gravity = np.asarray(calibrator.gravityDv.toEuclidean()).ravel()
    report['gravity'] = dict(target=gravity.tolist(), norm=float(np.linalg.norm(gravity)),
                             fixed=not calibrator.estimateGravityLength)
    report['imus'] = []
    for i, imu in enumerate(calibrator.ImuList):
        item = dict(id='imu%d' % i)
        for key in ('gyro', 'accel'):
            sensor = item['id'] + '/' + key
            item[key] = residuals([getattr(imu, key + 'Errors')], report['warnings'], sensor)
            item[key]['bias'] = bias_series(imu, getattr(imu, key + 'BiasDv'))
            if not item[key]['bias']:
                report['warnings'].append(sensor + ': нет оценок смещения')
        report['imus'].append(item)
    return report
