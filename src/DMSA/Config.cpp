/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/Config.h"

#include <stdexcept>
#include <string>

namespace dmsa
{

namespace
{

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::invalid_argument(std::string("Invalid configuration: ") + message);
}

} // namespace

void Config::validate() const
{
    require(numThreads >= 1, "num_threads must be at least 1");

    require(maxNumPointsPerScan >= 1, "max_num_points_per_scan must be positive");
    require(minGridSize > 0.0f, "min_grid_size must be positive");
    require(minDist >= 0.0f && minDist < maxDist, "min_dist must be in [0, max_dist)");
    require((lidarToImu.rotation * lidarToImu.rotation.transpose()).isIdentity(1e-3) &&
                lidarToImu.translation.allFinite(),
            "the extrinsic transformation is not a rigid transformation");

    require(numCloudsSubmap >= 2, "num_clouds_submap must be at least 2");
    require(numControlPoses >= 3, "num_control_poses must be at least 3");
    require(timeResolution > 0.0, "dt_res must be positive");
    require(maxScanGap > 0.0, "max_scan_gap must be positive");
    require(minNumPointsGauss >= 4, "min_num_points_gauss must be at least 4");
    require(numIterSlidingWindowOptim >= 0, "num_iter_sliding_window_optim must not be negative");
    require(alphaSlidingWindowImu > 0.0 && alphaSlidingWindowNoImu > 0.0, "alpha_sliding_window_* must be positive");
    require(maxStepSlidingWindowImu > 0.0 && maxStepSlidingWindowNoImu > 0.0,
            "max_step_sliding_window_* must be positive");

    require(sigmaGyr > 0.0 && sigmaAcc > 0.0, "sigma_gyr and sigma_acc must be positive");
    require(imuFactorWeightSubmap >= 0.0, "imu_factor_weight_submap must not be negative");
    require(gyroBiasGain >= 0.0 && gyroBiasGain <= 1.0, "gyro_bias_gain must be in [0, 1]");
    require(accBiasGain >= 0.0 && accBiasGain <= 1.0, "acc_bias_gain must be in [0, 1]");
    require(gravityNorm > 0.0, "gravity_norm must be positive");

    require(distNewKeyframe > 0.0, "dist_new_keyframe must be positive");
    require(minTrackingOverlap <= minOverlapNewKeyframe,
            "min_tracking_overlap must not be greater than min_overlap_new_keyframe");
    require(closestKKeyframesAsStaticPoints >= 1, "closest_k_keyframes_as_static_points must be at least 1");
    require(lastNKeyframesForOptim >= 2, "last_n_keyframes_for_optim must be at least 2");
    require(minNumPointsGaussKey >= 4, "min_num_points_gauss_key must be at least 4");
    require(numIterKeyframeOptim >= 0, "num_iter_keyframe_optim must not be negative");
    require(alphaKeyframeOptim > 0.0 && maxStepKeyframeOptim > 0.0,
            "alpha_keyframe_optim and max_step_keyframe_optim must be positive");

    require(loopSearchRadius > 0.0, "loop_search_radius must be positive");
    require(loopMinOverlap > 0.0 && loopMinOverlap <= 1.0, "loop_min_overlap must be in (0, 1]");

    require(gridSize1Factor > 0.0 && gridSize2Factor > 0.0, "grid size factors must be positive");
    require(planarityExponent >= 0.0, "planarity_exponent must not be negative");
}

} // namespace dmsa
