/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <cstdint>

#include <Eigen/Core>

#include "DMSA/Geometry.h"

namespace dmsa
{

/// All parameters of the SLAM pipeline. The names correspond to the keys in config/slam_settings.yaml.
struct Config
{
    // general
    int numThreads = 4;
    std::uint32_t randomSeed = 42;

    // preprocessing
    int maxNumPointsPerScan = 3000; ///< can only be exceeded by points closer than minDistanceDs
    float minGridSize = 0.07f;      ///< lower limit for the adaptive voxel size of the downsampling [m]
    float minDistanceDs = 0.0f;     ///< [m]
    float minDist = 0.1f;           ///< closer points are removed [m]
    float maxDist = 300.0f;         ///< more distant points are removed [m]
    Pose lidarToImu;

    // sliding window
    int numCloudsSubmap = 5;
    int numControlPoses = 6;
    double timeResolution = 0.001; ///< [s]
    double maxScanGap = 1.0;       ///< the sliding window is restarted after longer gaps [s]
    int minNumPointsGauss = 10;
    int numIterSlidingWindowOptim = 10;
    double alphaSlidingWindowImu = 1.0;
    double alphaSlidingWindowNoImu = 0.7;
    double maxStepSlidingWindowImu = 0.05;  ///< [rad], [m]
    double maxStepSlidingWindowNoImu = 0.3; ///< [rad], [m]
    double epsilonSlidingWindowOpt = 1e-5;

    // IMU
    bool useImu = true;
    double timeshiftLidar2Imu = 0.0; ///< is added to the stamps of the IMU measurements [s]
    double sigmaGyr = 0.003;         ///< noise per measurement [rad/s]
    double sigmaAcc = 0.1;           ///< noise per measurement [m/s^2]
    double imuFactorWeightSubmap = 0.1;
    double gyroBiasGain = 0.02; ///< gain of the online bias estimation per scan, 0 disables it
    double accBiasGain = 0.0;   ///< gain of the online bias estimation per scan, 0 disables it
    double gravityNorm = 9.805; ///< [m/s^2]

    // keyframes
    double distNewKeyframe = 5.0;         ///< [m]
    double minOverlapNewKeyframe = 0.75;  ///< new keyframe if the overlap with the map is smaller
    double minTrackingOverlap = 0.15;     ///< tracking is considered as lost if the overlap is smaller
    int closestKKeyframesAsStaticPoints = 3;
    double distStaticPointsKeyframe = 30.0; ///< [m]
    int lastNKeyframesForOptim = 100;

    // keyframe optimisation
    bool optimizeSlidingWindowKeyframes = true;
    int minNumPointsGaussKey = 10;
    int numIterKeyframeOptim = 50;
    double alphaKeyframeOptim = 0.7;
    double maxStepKeyframeOptim = 0.01; ///< [rad], [m]
    double epsilonKeyframeOpt = 1e-4;
    bool useGravityTermInKeyframeOpt = true;
    double balancingFactorGravity = 1.0;
    double gravityOutlierThresh = 1.0; ///< [m/s^2]
    bool useOdometryTermInKeyframeOpt = true;
    double balancingFactorOdometry = 1000.0;

    // loop closure
    bool useLoopClosure = true;
    double loopSearchRadius = 5.0; ///< [m]
    double loopMinOverlap = 0.6;   ///< required overlap after the registration
    bool optimizeKeyframesAfterLoopClosure = false; ///< DMSA of all keyframes of the loop

    /// Joint DMSA of all keyframes after the last scan, see DmsaSlam::optimizeMap().
    bool useGlobalOptimization = false;

    // point sets
    double gridSize1Factor = 2.0;
    double gridSize2Factor = 5.0;
    double planarityExponent = 0.0;

    Eigen::Vector3d gravity() const { return {0.0, 0.0, -gravityNorm}; }

    /// @throws std::invalid_argument with a description of the first invalid parameter
    void validate() const;
};

} // namespace dmsa
