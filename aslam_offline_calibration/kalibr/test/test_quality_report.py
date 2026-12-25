"""Run with python3 test/test_quality_report.py; only NumPy is needed."""
import json
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as Obj

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python' / 'kalibr_common'))
import quality_report as qr


def error(x, weight=4):
    return Obj(error=lambda: np.array([x, 0]), evaluateError=lambda: weight*x*x)


def fixture():
    camera = Obj(cornerUncertainty=0.75, camConfig=Obj(getResolution=lambda: [640, 480], getIntrinsics=lambda: ('pinhole', []),
                               getDistortion=lambda: ('radtan', [])),
                 dataset=Obj(numImages=lambda: 3, header_times_ns=[0, 33000000, 66000000]),
                 allReprojectionErrors=[[error(0.321, 1)], [error(-0.321, 1)]])
    transform = Obj(T=lambda: np.eye(4), inverse=lambda: transform)
    chain = Obj(camList=[camera], getResultTimeShift=lambda i: -0.008186, getResultTrafoImuToCam=lambda i: transform)
    bias = Obj(spline=lambda: Obj(t_min=lambda: 0, t_max=lambda: 3, evalD=lambda t, d: [t, -t, t/2]))
    imu = Obj(gyroErrors=[error(0.032)], accelErrors=[error(0.0385)], accelBiasDv=bias, gyroBiasDv=bias,
              imuData=[Obj(stamp=Obj(toSec=lambda t=t: t)) for t in (1, 2)])
    cal = Obj(CameraChain=chain, estimateGravityLength=False, gravityDv=Obj(toEuclidean=lambda: [0, 9.80655, 0]), ImuList=[imu])
    result = Obj(iterations=8, failedIterations=0, JFinal=1, dXFinal=0, dJFinal=0, linearSolverFailure=False)
    args = Obj(no_time=False, perform_synchronization=False, max_iter=30)
    return cal, result, args


class ReportTest(unittest.TestCase):
    def test_lengths(self):
        points = []
        values = qr.residuals([[error(-1), None], [error(1)]], [], 'cam0', points)
        self.assertEqual(points, [[-1, 0, 0], [1, 0, 1]])
        self.assertEqual(values['raw'], dict(mean=1, median=1, std=0))
        self.assertEqual(values['normalized']['mean'], 2)
        warnings = []
        self.assertIsNone(qr.residuals([[]], warnings, 'cam0')['raw'])
        self.assertTrue(warnings)

    def test_imu(self):
        cal, result, args = fixture()
        report = qr.imu_report(cal, result, args)
        cam = report['cameras'][0]
        self.assertEqual(cam['corner_sigma_px'], 0.75)
        self.assertEqual(cam['period_s'], 0.033)
        self.assertEqual(cam['shift_s'], -0.008186)
        self.assertTrue(report['gravity']['fixed'])
        self.assertEqual(report['gravity']['norm'], 9.80655)
        self.assertEqual(report['imus'][0]['gyro']['bias'][1], [1, 2, -2, 1])
        self.assertEqual(report['imus'][0]['accel']['normalized']['mean'], 0.077)
        json.dumps(report, allow_nan=False)
        args.no_time = True
        result.iterations = args.max_iter
        report = qr.imu_report(cal, result, args)
        self.assertEqual(report['solver']['status'], 'failed')
        self.assertIsNone(report['cameras'][0]['shift_s'])
        self.assertIsNone(qr.frame_period([1, 2, 2]))
        self.assertIsNone(qr.frame_period([]))


if __name__ == '__main__':
    unittest.main()
