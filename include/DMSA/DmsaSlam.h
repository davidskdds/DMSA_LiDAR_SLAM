/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <random>
#include <vector>

#include <Eigen/Core>

#include "DMSA/Config.h"
#include "DMSA/ContinuousTrajectory.h"
#include "DMSA/DmsaOptimizer.h"
#include "DMSA/ImuBuffer.h"
#include "DMSA/KeyframeMap.h"
#include "DMSA/LoopClosure.h"
#include "DMSA/PointTypes.h"
#include "DMSA/ScanPreprocessor.h"
#include "DMSA/SlidingWindowProblem.h"
#include "DMSA/TrajectoryLog.h"

namespace dmsa
{

/// Result of the sliding window optimisation for one scan.
struct FrameResult
{
    double stamp = 0.0; ///< start of the sliding window [s]
    Pose pose;          ///< IMU pose at the stamp
    double overlap = 0.0;
    int numStaticPoints = 0;
    bool isKeyframe = false;
    bool isTracking = true; ///< false if the scans could not be registered reliably to the map
    OptimizationSummary optimization;
};

/// LiDAR-inertial SLAM based on Dense Multi Scan Adjustment.
///
/// The latest scans are adjusted together with points of the map and IMU measurements. New keyframes are added if the
/// sensor moved or the overlap decreases, and all related keyframes are optimised afterwards.
class DmsaSlam
{
public:
    /// @throws std::invalid_argument if the configuration is invalid
    explicit DmsaSlam(const Config &config);

    /// Adds an IMU measurement. The stamp is corrected with the configured time shift.
    void addImuMeasurement(ImuSample sample);

    /// Adds a raw scan. Scans are processed with a delay of one scan, so that all IMU measurements are available.
    /// @return empty if no pose was estimated, for example because the sliding window is not filled yet
    std::optional<FrameResult> addScan(LidarScan rawScan);

    /// Processes the last scan, which is still waiting for IMU measurements.
    std::optional<FrameResult> finish();

    /// Optimises all keyframes of the map together. This is intended for the end of the processing.
    /// @return false if the optimisation failed. The map is not changed in this case.
    bool optimizeMap();

    const KeyframeMap &map() const { return map_; }
    int numLoops() const { return loopClosure_.numLoops(); }
    const Eigen::Vector3d &gyroscopeBias() const { return gyroscopeBias_; }
    const Eigen::Vector3d &accelerometerBias() const { return accelerometerBias_; }

    /// Poses of all processed scans according to the current state of the map.
    std::vector<StampedPose> trajectory() const { return trajectoryLog_.worldPoses(map_); }

    /// Points of the sliding window in the world frame.
    std::vector<Eigen::Vector3f> windowPoints() const;

private:
    /// IMU measurements of the current window.
    struct WindowImuData
    {
        std::vector<ImuPreintegration> intervals; ///< between consecutive control poses
        Eigen::Vector3d deltaPosition = Eigen::Vector3d::Zero();    ///< over the whole window
        Eigen::Matrix3d deltaRotation = Eigen::Matrix3d::Identity(); ///< over the whole window
    };

    std::optional<FrameResult> processScan(const LidarScan &rawScan);
    void handleScanGap(const LidarScan &scan);

    void initializeImuBias(double windowEnd);
    /// The orientation relative to gravity can only be determined for the first pose of the map, hence the mapping must
    /// not start without IMU measurements. If there are none after some scans, the IMU is not used at all.
    /// @return true if the current scan must be skipped
    bool waitForFirstImuData();
    std::optional<WindowImuData> preintegrateImu(const ContinuousTrajectory &trajectory) const;
    void predictTrajectory(ContinuousTrajectory &trajectory, const std::optional<WindowImuData> &imuData) const;
    Eigen::Matrix3d initialOrientation(const ContinuousTrajectory &trajectory) const;

    /// @param scale factor for search radius and voxel size, larger than one to recover the tracking
    StaticPointSelection selectStaticPoints(const ContinuousTrajectory &trajectory, float scale);
    /// Coarse to fine registration with a larger radius of convergence. Both arguments are only changed if the overlap
    /// is sufficient afterwards.
    void recoverTracking(ContinuousTrajectory &trajectory, StaticPointSelection &staticPoints,
                         const std::optional<WindowImuData> &imuData);
    float overlapRadius() const;
    OptimizationSummary optimizeWindow(ContinuousTrajectory &trajectory, const std::vector<LidarPoint> &staticPoints,
                                       const std::optional<WindowImuData> &imuData, double gridFactor) const;

    Eigen::Vector3d estimateGravity(const ContinuousTrajectory &trajectory, const WindowImuData &imuData) const;
    void updateImuBias(const ContinuousTrajectory &trajectory, const WindowImuData &imuData);

    void addKeyframe(const ContinuousTrajectory &trajectory, const std::optional<WindowImuData> &imuData,
                     bool isConnected);
    void optimizeKeyframes(int firstId);
    /// Limits the number of optimised keyframes, except for an occasional optimisation of all linked keyframes.
    int limitOptimizationRange(int oldestLinkedId);
    void closeLoop(int oldestLinkedId);
    /// Updates keyframe poses and moves the sliding window rigidly with the latest keyframe.
    void updateKeyframePoses(int firstId, const std::vector<Pose> &poses);

    float windowGridSize() const;
    /// Points of the sliding window in the world frame according to the given trajectory.
    std::vector<Eigen::Vector3f> windowPositions(const ContinuousTrajectory &trajectory) const;

    Config config_;
    ScanPreprocessor preprocessor_;
    std::mt19937 randomGenerator_;

    ImuBuffer imuBuffer_;
    bool isImuBiasInitialized_ = false;
    bool isImuRejectionReported_ = false;
    int numScansWithoutImu_ = 0; ///< at the beginning of the sequence
    Eigen::Vector3d gyroscopeBias_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d accelerometerBias_ = Eigen::Vector3d::Zero();

    std::optional<LidarScan> pendingScan_;
    std::deque<LidarScan> window_;
    std::optional<ContinuousTrajectory> trajectory_; ///< result of the previous sliding window optimisation
    std::optional<Pose> resumePose_;                 ///< last known pose after a gap between scans
    int numLostScans_ = 0;

    KeyframeMap map_;
    LoopClosure loopClosure_;
    int lastFullOptimizationId_ = 0; ///< latest keyframe when all linked keyframes were optimised
    TrajectoryLog trajectoryLog_;
};

} // namespace dmsa
