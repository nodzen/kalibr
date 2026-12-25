import sys

import aslam_cv_backend as acvb
import numpy as np
import sm
from kalibr_common import ConfigReader as cr


def getReprojectionErrorStatistics(errors):
    values = [e for view in errors if view is not None for e in view if e is not None]
    if not values:
        raise RuntimeError("No valid reprojection errors")
    return np.mean(values, axis=0), np.std(values, axis=0)


def getReprojectionErrors(calibrator, cam_id):
    # Keep view and corner indices aligned for outlier rejection.
    return [[None if e is None else e.getMeasurement() - e.getPredictedMeasurement()
             for e in view.rerrs[cam_id]] if cam_id in view.rerrs else None
            for view in calibrator.views]


def recoverCovariance(cself):
    #Covariance ordering (=dv ordering)
    #ORDERING:   N=num cams
    #            1. all baselines (q, t) -> 6 * (N-1)
    #            2. camera -->  sum(sub) * N
    #                a) distortion --> 4
    #                b) projection --> omni:5, pinhole: 4
    #                c) shutter    --> 0
    
    numCams = len(cself.cameras)
    est_stds = np.sqrt(cself.estimator.getSigma2Theta().diagonal())

    #split the variance for baselines
    baseline_cov = est_stds[0:6*(numCams-1)]
    std_baselines = np.array(baseline_cov).reshape(numCams-1,6).tolist()
    
    #split camera cov
    cam_cov = est_stds[6*(numCams-1):]
    std_cameras = list()
    
    offset=0
    for cidx, cam in enumerate(cself.cameras):
        nt = cam.geometry.minimalDimensionsDistortion() +  \
             cam.geometry.minimalDimensionsProjection() +  \
             cam.geometry.minimalDimensionsShutter()
        
        std_cameras.append( cam_cov[offset:offset+nt].flatten().tolist() )
        offset = offset+nt
    
    return std_baselines, std_cameras

def saveChainParametersYaml(cself, resultFile, graph):
    cameraModels = {acvb.DistortedPinhole: 'pinhole',
                    acvb.EquidistantPinhole: 'pinhole',
                    acvb.FovPinhole: 'pinhole',
                    acvb.Omni: 'omni',
                    acvb.DistortedOmni: 'omni',
                    acvb.ExtendedUnified: 'eucm',
                    acvb.DoubleSphere: 'ds'}
    distortionModels = {acvb.DistortedPinhole: 'radtan',
                        acvb.EquidistantPinhole: 'equidistant',
                        acvb.FovPinhole: 'fov',
                        acvb.Omni: 'none',
                        acvb.DistortedOmni: 'radtan',
                        acvb.ExtendedUnified: 'none',
                        acvb.DoubleSphere: 'none'}

    chain = cr.CameraChainParameters(resultFile, createYaml=True)
    for cam_id, cam in enumerate(cself.cameras):
        cameraModel = cameraModels[cam.model]
        distortionModel = distortionModels[cam.model]

        #create new config file
        camParams = cr.CameraParameters(resultFile, createYaml=True)
        camParams.setRosTopic(cam.dataset.topic)

        #set the data
        P = cam.geometry.projection()
        if cameraModel == 'omni':
            camParams.setIntrinsics(cameraModel, [P.xi(), P.fu(), P.fv(), P.cu(), P.cv()] )
        elif cameraModel == 'pinhole':
            camParams.setIntrinsics(cameraModel, [P.fu(), P.fv(), P.cu(), P.cv()] )
        elif cameraModel == 'eucm':
            camParams.setIntrinsics(cameraModel, [P.alpha(), P.beta(), P.fu(), P.fv(), P.cu(), P.cv()] )
        elif cameraModel == 'ds':
            camParams.setIntrinsics(cameraModel, [P.xi(), P.alpha(), P.fu(), P.fv(), P.cu(), P.cv()] )
        else:
            raise RuntimeError("Invalid camera model {}.".format(cameraModel))
        camParams.setResolution( [P.ru(), P.rv()] )
        dist_coeffs = P.distortion().getParameters().flatten()
        camParams.setDistortion( distortionModel, dist_coeffs)

        chain.addCameraAtEnd(camParams)

    for cam_id, cam in enumerate(cself.cameras):
        overlaps = graph.getCamOverlaps(cam_id)
        chain.setCamOverlaps(cam_id, overlaps)
        
    #print all baselines in the camera chain
    for bidx, baseline_dv in enumerate(cself.baselines):
        baseline = sm.Transformation( baseline_dv.T() )
        camNr = bidx+1
        chain.setExtrinsicsLastCamToHere(camNr, baseline)

    chain.writeYaml()


def exportPoses(cself, filename):
    
    # Append our header, and select times at IMU rate
    f = open(filename, 'w')
    print("#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z []", file=f)
    
    # Times are in nanoseconds -> convert to seconds
    # Use the ETH groundtruth csv format [t,q,p,v,bg,ba]
    views = sorted(cself.views, key=lambda x: x.timestamp)
    for view in views:
        T_target_camera = sm.Transformation(view.dv_T_target_camera.T())
        position = T_target_camera.t()
        orientation = T_target_camera.q()
        print("{:.0f},".format(1e9 * view.timestamp) + ",".join(map("{:.6f}".format, position)) \
               + "," + ",".join(map("{:.6f}".format, orientation)) , file=f)

def saveResultTxt(cself, filename="camera_calibration_result.txt"):
    f1=open(filename, 'w')
    printParameters(cself, f1)

def printParameters(cself, dest=sys.stdout):

    print("Calibration results ", file=dest)
    print("====================", file=dest)

    #get the covariances
    std_baselines, std_cameras = recoverCovariance(cself)

    #print cameras
    print("Camera-system parameters:", file=dest)
    for cidx, cam in enumerate(cself.cameras):
        d = cam.geometry.projection().distortion().getParameters().flatten()
        p = cam.geometry.projection().getParameters().flatten()
        dd = std_cameras[cidx][0:d.shape[0]]
        dp = std_cameras[cidx][d.shape[0]:]
        print("cam{0} ({1}):".format(cidx, cam.dataset.topic), file=dest) 
        print("    type: %s" % ( type(cam.geometry) ), file=dest) 
        print("    distortion: %s +- %s" % (d, np.array(dd)), file=dest)
        print("    projection: %s +- %s" % (p, np.array(dp)), file=dest)
        
        #reproj error statistics
        rerrs = getReprojectionErrors(cself, cidx)
        if any(e is not None for view in rerrs if view for e in view):
            me, se = getReprojectionErrorStatistics(rerrs)
            try:
              print("    reprojection error: [%f, %f] +- [%f, %f]" % (me[0], me[1], se[0], se[1]), file=dest)
            except:
              print("    failed printing the reprojection error!", file=dest)
            print(file=dest)

    #print baselines
    for bidx, baseline in enumerate(cself.baselines):
        T = sm.Transformation( baseline.T() )
        dq = std_baselines[bidx][0:3]
        dt = std_baselines[bidx][3:6]
        print("baseline T_{1}_{0}:".format(bidx, bidx+1), file=dest) 
        print("    q: %s +- %s" % (T.q(), np.array(dq)), file=dest)
        print("    t: %s +- %s" % (T.t(), np.array(dt)), file=dest)
        print(file=dest)
    
    print("", file=dest)
    print("", file=dest)
    print("Target configuration", file=dest)
    print("====================", file=dest)
    print("", file=dest)

    cself.cameras[0].ctarget.targetConfig.printDetails(dest)
