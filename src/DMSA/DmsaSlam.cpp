/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/DmsaSlam.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

#include "DMSA/KeyframeProblem.h"

namespace dmsa
{

namespace
{

constexpr double kMaxImuTimeDifference = 0.1; ///< [s]
constexpr int kNumNormalNeighbors = 6;

// Static periods are detected with these limits. Only then the angular velocity equals the bias.
constexpr double kStaticInitializationPeriod = 0.5;   ///< [s]
constexpr int kMinStaticSamples = 20;
constexpr double kMaxStaticAngularVelocity = 0.05;    ///< [rad/s]
constexpr double kMaxStaticAngularDeviation = 0.05;   ///< [rad/s]
constexpr double kMaxGyroscopeBias = 0.1;             ///< [rad/s]
constexpr double kMaxAccelerometerBias = 0.5;         ///< [m/s^2]

/// Search radii and voxel sizes are multiplied with these factors to recover the tracking.
constexpr double kRecoveryGridFactors[] = {4.0, 2.0};
/// The result of the optimisation is discarded if the overlap decreases to less than this ratio.
constexpr double kMinOverlapRatioAfterOptimization = 0.8;
/// Minimum distance of points that are considered as overlapping [m]. With smaller values, the overlap of fine point
/// clouds would be underestimated and too many keyframes would be added.
constexpr float kMinOverlapRadius = 0.15f;
/// Number of keyframes that are optimised with each new keyframe.
constexpr int kNumRecentKeyframes = 15;
/// All linked keyframes are optimised if this number of keyframes was added since the last time.
constexpr int kFullOptimizationInterval = 10;
/// The joint optimisation of many keyframes must be able to correct accumulated errors. Hence the odometry has a lower
/// weight than in the optimisation with each new keyframe.
constexpr double kAlignmentOdometryFactor = 0.01;
/// The IMU is not used if there are no measurements for this number of scans at the beginning.
constexpr int kMaxScansWithoutImu = 20;
/// After this number of lost scans a keyframe is added, so that the mapping can continue in unknown areas.
constexpr int kMaxLostScans = 5;

/// @param gridSize the voxel sizes are relative to this size
KeyframeProblemSettings makeKeyframeProblemSettings(const Config &config, float gridSize)
{
    KeyframeProblemSettings settings;
    settings.pointSets.voxelSizes = {static_cast<float>(config.gridSize1Factor * gridSize),
                                     static_cast<float>(config.gridSize2Factor * gridSize)};
    settings.pointSets.minPointsPerSet = config.minNumPointsGaussKey;
    settings.pointSets.gaussian.planarityExponent = config.planarityExponent;
    settings.pointSets.numThreads = config.numThreads;
    settings.gravity = config.gravity();
    settings.useGravity = config.useImu && config.useGravityTermInKeyframeOpt;
    settings.gravityWeight = config.balancingFactorGravity;
    settings.useOdometry = config.useOdometryTermInKeyframeOpt;
    settings.odometryWeight = config.balancingFactorOdometry;
    return settings;
}

OptimizerSettings makeKeyframeOptimizerSettings(const Config &config)
{
    OptimizerSettings settings;
    settings.maxIterations = config.numIterKeyframeOptim;
    settings.stepScale = config.alphaKeyframeOptim;
    settings.maxStep = config.maxStepKeyframeOptim;
    settings.minStepNorm = config.epsilonKeyframeOpt;
    return settings;
}

KeyframeAlignmentSettings makeKeyframeAlignmentSettings(const Config &config)
{
    KeyframeAlignmentSettings settings{makeKeyframeProblemSettings(config, 1.0f), makeKeyframeOptimizerSettings(config)};
    settings.problem.odometryWeight *= kAlignmentOdometryFactor;
    return settings;
}

LoopClosureSettings makeLoopClosureSettings(const Config &config)
{
    LoopClosureSettings settings;
    settings.searchRadius = config.loopSearchRadius;
    settings.minOverlap = config.loopMinOverlap;
    settings.numThreads = config.numThreads;
    settings.optimizeKeyframes = config.optimizeKeyframesAfterLoopClosure;
    settings.keyframeAlignment = makeKeyframeAlignmentSettings(config);
    return settings;
}

std::pair<double, double> stampRange(const LidarScan &scan)
{
    const auto range = std::minmax_element(scan.points.begin(), scan.points.end(),
                                           [](const LidarPoint &a, const LidarPoint &b) { return a.stamp < b.stamp; });
    return {range.first->stamp, range.second->stamp};
}

} // namespace

DmsaSlam::DmsaSlam(const Config &config)
    : config_((config.validate(), config)), preprocessor_(config), randomGenerator_(config.randomSeed),
      map_(config.lastNKeyframesForOptim), loopClosure_(makeLoopClosureSettings(config))
{
}

void DmsaSlam::addImuMeasurement(ImuSample sample)
{
    sample.stamp += config_.timeshiftLidar2Imu;
    if (!imuBuffer_.add(sample) && !isImuRejectionReported_)
    {
        isImuRejectionReported_ = true;
        std::cerr << "[dmsa] IMU measurement with invalid values or inconsistent stamp " << sample.stamp
                  << " is ignored, further ones are not reported\n";
    }
}

std::optional<FrameResult> DmsaSlam::addScan(LidarScan rawScan)
{
    std::optional<LidarScan> scanToProcess = std::move(pendingScan_);
    pendingScan_ = std::move(rawScan);
    return scanToProcess ? processScan(*scanToProcess) : std::nullopt;
}

std::optional<FrameResult> DmsaSlam::finish()
{
    std::optional<LidarScan> scanToProcess = std::move(pendingScan_);
    pendingScan_.reset();
    return scanToProcess ? processScan(*scanToProcess) : std::nullopt;
}

bool DmsaSlam::optimizeMap()
{
    std::vector<Pose> poses;
    for (int id = 0; id < map_.size(); ++id)
        poses.push_back(map_.at(id).pose);
    const std::optional<std::vector<Pose>> result =
        alignKeyframes(map_, 0, poses, makeKeyframeAlignmentSettings(config_));
    if (!result)
        return false;

    double maxCorrection = 0.0;
    for (std::size_t i = 0; i < poses.size(); ++i)
        maxCorrection = std::max(maxCorrection, ((*result)[i].translation - poses[i].translation).norm());
    std::cerr << "[dmsa] Global optimisation of " << poses.size() << " keyframes, maximum correction: " << maxCorrection
              << " m\n";
    updateKeyframePoses(0, *result);
    map_.resetOdometry();
    return true;
}

std::optional<FrameResult> DmsaSlam::processScan(const LidarScan &rawScan)
{
    LidarScan scan = preprocessor_.process(rawScan);
    if (scan.points.empty())
    {
        std::cerr << "[dmsa] Scan without valid points is skipped\n";
        return std::nullopt;
    }

    handleScanGap(scan);
    window_.push_back(std::move(scan));
    if (window_.size() < static_cast<std::size_t>(config_.numCloudsSubmap))
        return std::nullopt;

    double startStamp = std::numeric_limits<double>::max();
    double endStamp = std::numeric_limits<double>::lowest();
    for (const LidarScan &windowScan : window_)
    {
        const auto [first, last] = stampRange(windowScan);
        startStamp = std::min(startStamp, first);
        endStamp = std::max(endStamp, last);
    }

    ContinuousTrajectory trajectory(startStamp, endStamp + config_.timeResolution, config_.numControlPoses);
    if (config_.useImu && !isImuBiasInitialized_)
        initializeImuBias(trajectory.endStamp());
    const std::optional<WindowImuData> imuData = preintegrateImu(trajectory);
    if (config_.useImu && !imuData && map_.empty() && waitForFirstImuData())
    {
        window_.pop_front();
        return std::nullopt;
    }
    predictTrajectory(trajectory, imuData);

    FrameResult result;
    StaticPointSelection staticPoints;
    if (!map_.empty())
    {
        staticPoints = selectStaticPoints(trajectory, 1.0f);
        if (staticPoints.overlap < config_.minTrackingOverlap)
            recoverTracking(trajectory, staticPoints, imuData);
    }

    const ContinuousTrajectory prediction = trajectory;
    // A few incidental matches would pull the scans towards a wrong pose. In this case, the trajectory is only estimated
    // from the scans in the window and the IMU.
    const bool isOverlapSufficient = !map_.empty() && staticPoints.overlap >= config_.minTrackingOverlap;
    const std::vector<LidarPoint> noStaticPoints;
    result.optimization =
        optimizeWindow(trajectory, isOverlapSufficient ? staticPoints.points : noStaticPoints, imuData, 1.0);

    // A correct registration does not reduce the overlap with the static points.
    bool isRegistrationPlausible = true;
    if (isOverlapSufficient)
    {
        const double optimizedOverlap =
            computeOverlap(windowPositions(trajectory), staticPoints.points, overlapRadius(), config_.numThreads);
        isRegistrationPlausible = optimizedOverlap > kMinOverlapRatioAfterOptimization * staticPoints.overlap;
        if (!isRegistrationPlausible)
            trajectory = prediction;
    }

    result.stamp = trajectory.startStamp();
    result.overlap = staticPoints.overlap;
    result.numStaticPoints = static_cast<int>(staticPoints.points.size());
    result.isTracking =
        map_.empty() || (isOverlapSufficient && isRegistrationPlausible && result.optimization.isUsable());
    numLostScans_ = result.isTracking ? 0 : numLostScans_ + 1;

    if (imuData && result.isTracking)
        updateImuBias(trajectory, *imuData);

    trajectory_ = trajectory;
    const Pose &currentPose = trajectory.controlPoses().front();

    const bool isMapExtended =
        map_.empty() || staticPoints.overlap < config_.minOverlapNewKeyframe ||
        (currentPose.translation - map_.latest().pose.translation).norm() > config_.distNewKeyframe;
    result.isKeyframe = isMapExtended && (result.isTracking || numLostScans_ >= kMaxLostScans);

    if (result.isKeyframe)
    {
        if (!result.isTracking)
            std::cerr << "[dmsa] Tracking lost, the mapping continues without connection to the previous map\n";
        addKeyframe(trajectory, imuData, result.isTracking);
        numLostScans_ = 0;
        if (config_.optimizeSlidingWindowKeyframes && staticPoints.oldestKeyframeId >= 0)
            optimizeKeyframes(limitOptimizationRange(staticPoints.oldestKeyframeId));
        if (config_.useLoopClosure)
            closeLoop(staticPoints.oldestKeyframeId >= 0 ? staticPoints.oldestKeyframeId : map_.size() - 1);
        trajectoryLog_.add(result.stamp, map_.size() - 1, Pose());
    }
    else
    {
        const int referenceId = staticPoints.bestKeyframeId >= 0 ? staticPoints.bestKeyframeId : map_.size() - 1;
        trajectoryLog_.add(result.stamp, referenceId, map_.at(referenceId).pose.inverse() * currentPose);
    }

    result.pose = trajectory_->controlPoses().front();
    window_.pop_front();
    return result;
}

void DmsaSlam::handleScanGap(const LidarScan &scan)
{
    if (window_.empty())
        return;
    const double gap = stampRange(scan).first - stampRange(window_.back()).second;
    if (std::abs(gap) <= config_.maxScanGap)
        return;

    std::cerr << "[dmsa] Gap of " << gap << " s between scans, the sliding window is restarted\n";
    if (trajectory_)
        resumePose_ = trajectory_->controlPoses().back();
    trajectory_.reset();
    window_.clear();
}

float DmsaSlam::windowGridSize() const
{
    const auto finest = std::min_element(window_.begin(), window_.end(), [](const LidarScan &a, const LidarScan &b) {
        return a.gridSize < b.gridSize;
    });
    return finest->gridSize;
}

std::vector<Eigen::Vector3f> DmsaSlam::windowPoints() const
{
    return trajectory_ ? windowPositions(*trajectory_) : std::vector<Eigen::Vector3f>();
}

std::vector<Eigen::Vector3f> DmsaSlam::windowPositions(const ContinuousTrajectory &trajectory) const
{
    std::vector<Eigen::Vector3f> result;
    for (const LidarScan &scan : window_)
        for (const LidarPoint &point : scan.points)
            result.push_back((trajectory.poseAt(point.stamp) * point.position.cast<double>()).cast<float>());
    return result;
}

bool DmsaSlam::waitForFirstImuData()
{
    if (++numScansWithoutImu_ < kMaxScansWithoutImu)
        return true;
    std::cerr << "[dmsa] No IMU measurements at the beginning of the sequence, the IMU is not used\n";
    config_.useImu = false;
    return false;
}

void DmsaSlam::initializeImuBias(double windowEnd)
{
    if (imuBuffer_.empty())
        return;

    const double start = imuBuffer_.oldest().stamp;
    const ImuStatistics statistics = imuBuffer_.statistics(start, std::min(windowEnd, start + kStaticInitializationPeriod));
    const bool hasEnoughSamples = statistics.numSamples >= kMinStaticSamples;
    if (!hasEnoughSamples && windowEnd < start + kStaticInitializationPeriod)
        return; // repeated with the next scan
    isImuBiasInitialized_ = true;

    if (hasEnoughSamples && statistics.meanAngularVelocity.norm() < kMaxStaticAngularVelocity &&
        statistics.angularVelocityDeviation < kMaxStaticAngularDeviation)
    {
        gyroscopeBias_ = statistics.meanAngularVelocity;
        std::cerr << "[dmsa] Gyroscope bias from static period: " << gyroscopeBias_.transpose() << " rad/s\n";
    }
    else if (!hasEnoughSamples)
    {
        std::cerr << "[dmsa] Too few IMU measurements, the gyroscope bias is initialised with zero\n";
    }
    else
    {
        std::cerr << "[dmsa] The sensor moves at the beginning (mean angular velocity "
                  << statistics.meanAngularVelocity.norm() << ", deviation " << statistics.angularVelocityDeviation
                  << " rad/s), the gyroscope bias is initialised with zero\n";
    }
}

std::optional<DmsaSlam::WindowImuData> DmsaSlam::preintegrateImu(const ContinuousTrajectory &trajectory) const
{
    if (!config_.useImu || imuBuffer_.empty())
        return std::nullopt;

    const double interval = trajectory.controlInterval();
    const int numSteps = std::max(2, static_cast<int>(std::round(interval / config_.timeResolution)));
    const double timeStep = interval / numSteps;

    // The configured noise refers to the measurement rate of the sensor. It is converted to the integration rate.
    const double samplePeriod = std::max(imuBuffer_.medianSamplePeriod(), timeStep);
    const double noiseScale = samplePeriod / timeStep;
    const Eigen::Matrix3d gyroscopeCovariance =
        noiseScale * config_.sigmaGyr * config_.sigmaGyr * Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d accelerometerCovariance =
        noiseScale * config_.sigmaAcc * config_.sigmaAcc * Eigen::Matrix3d::Identity();

    WindowImuData result;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    for (int i = 0; i + 1 < trajectory.numControlPoses(); ++i)
    {
        ImuPreintegration preintegration(gyroscopeCovariance, accelerometerCovariance);
        for (int step = 0; step < numSteps; ++step)
        {
            const double stamp = trajectory.controlStamp(i) + (step + 0.5) * timeStep;
            const std::optional<ImuSample> sample = imuBuffer_.interpolate(stamp, kMaxImuTimeDifference);
            if (!sample)
            {
                std::cerr << "[dmsa] Missing IMU measurements, the scan is processed without IMU\n";
                return std::nullopt;
            }
            preintegration.integrate(sample->angularVelocity - gyroscopeBias_,
                                     sample->acceleration - accelerometerBias_, timeStep);
        }

        result.deltaPosition += interval * velocity + result.deltaRotation * preintegration.deltaPosition();
        velocity += result.deltaRotation * preintegration.deltaVelocity();
        result.deltaRotation = result.deltaRotation * preintegration.deltaRotation();
        result.intervals.push_back(preintegration);
    }
    return result;
}

Eigen::Matrix3d DmsaSlam::initialOrientation(const ContinuousTrajectory &trajectory) const
{
    const ImuStatistics statistics = imuBuffer_.statistics(trajectory.startStamp(), trajectory.endStamp());
    if (statistics.numSamples == 0 || statistics.meanAcceleration.norm() < 0.5 * config_.gravityNorm)
        return Eigen::Matrix3d::Identity();
    // An accelerometer at rest measures the reaction to gravity. FromTwoVectors also handles opposite directions.
    return Eigen::Quaterniond::FromTwoVectors(statistics.meanAcceleration, -config_.gravity()).toRotationMatrix();
}

void DmsaSlam::predictTrajectory(ContinuousTrajectory &trajectory, const std::optional<WindowImuData> &imuData) const
{
    const int numControlPoses = trajectory.numControlPoses();

    if (!trajectory_)
    {
        // Beginning of the sequence or restart: constant position, rotations from the gyroscope if available.
        Pose pose;
        if (resumePose_)
            pose = *resumePose_;
        else if (imuData)
            pose.rotation = initialOrientation(trajectory);
        trajectory.setControlPose(0, pose);
        for (int i = 1; i < numControlPoses; ++i)
        {
            if (imuData)
                pose.rotation = pose.rotation * imuData->intervals[static_cast<std::size_t>(i - 1)].deltaRotation();
            trajectory.setControlPose(i, pose);
        }
        return;
    }

    // Use the previous result as far as possible.
    int lastKnown = 0;
    for (int i = 0; i < numControlPoses; ++i)
    {
        if (i > 0 && trajectory.controlStamp(i) >= trajectory_->endStamp())
            break;
        trajectory.setControlPose(i, trajectory_->poseAt(trajectory.controlStamp(i)));
        lastKnown = i;
    }

    Pose pose = trajectory.controlPoses()[static_cast<std::size_t>(lastKnown)];
    if (imuData)
    {
        Eigen::Vector3d velocity = trajectory_->velocityAt(trajectory.controlStamp(lastKnown));
        for (int i = lastKnown; i + 1 < numControlPoses; ++i)
        {
            const ImuPreintegration &interval = imuData->intervals[static_cast<std::size_t>(i)];
            const double duration = interval.duration();
            pose.translation += duration * velocity + 0.5 * duration * duration * config_.gravity() +
                                pose.rotation * interval.deltaPosition();
            velocity += duration * config_.gravity() + pose.rotation * interval.deltaVelocity();
            pose.rotation = normalizeRotation(pose.rotation * interval.deltaRotation());
            trajectory.setControlPose(i + 1, pose);
        }
        return;
    }

    // constant velocity
    const double interval = trajectory.controlInterval();
    const double referenceStamp = std::max(trajectory_->startStamp(), trajectory.controlStamp(lastKnown) - interval);
    const double referenceDuration = trajectory.controlStamp(lastKnown) - referenceStamp;
    if (referenceDuration < 0.5 * interval)
    {
        for (int i = lastKnown; i + 1 < numControlPoses; ++i)
            trajectory.setControlPose(i + 1, pose);
        return;
    }
    const Pose reference = trajectory_->poseAt(referenceStamp);
    const double scale = interval / referenceDuration;
    const Eigen::Matrix3d rotationStep = expSo3(scale * logSo3(reference.rotation.transpose() * pose.rotation));
    const Eigen::Vector3d translationStep =
        scale * (reference.rotation.transpose() * (pose.translation - reference.translation));
    for (int i = lastKnown; i + 1 < numControlPoses; ++i)
    {
        pose.translation += pose.rotation * translationStep;
        pose.rotation = normalizeRotation(pose.rotation * rotationStep);
        trajectory.setControlPose(i + 1, pose);
    }
}

StaticPointSelection DmsaSlam::selectStaticPoints(const ContinuousTrajectory &trajectory, float scale)
{
    return map_.selectStaticPoints(trajectory.controlPoses().front().translation, windowPositions(trajectory),
                                   scale * overlapRadius(), 0.5f * scale * windowGridSize(),
                                   config_.closestKKeyframesAsStaticPoints, config_.distStaticPointsKeyframe,
                                   config_.numThreads, randomGenerator_);
}

void DmsaSlam::recoverTracking(ContinuousTrajectory &trajectory, StaticPointSelection &staticPoints,
                               const std::optional<WindowImuData> &imuData)
{
    ContinuousTrajectory candidate = trajectory;
    for (const double factor : kRecoveryGridFactors)
    {
        const StaticPointSelection coarse = selectStaticPoints(candidate, static_cast<float>(factor));
        if (!optimizeWindow(candidate, coarse.points, imuData, factor).isUsable())
            return;
    }

    // Without sufficient overlap, the prediction is more reliable than the registration.
    StaticPointSelection candidatePoints = selectStaticPoints(candidate, 1.0f);
    if (candidatePoints.overlap < config_.minTrackingOverlap)
        return;
    trajectory = candidate;
    staticPoints = std::move(candidatePoints);
}

OptimizationSummary DmsaSlam::optimizeWindow(ContinuousTrajectory &trajectory,
                                             const std::vector<LidarPoint> &staticPoints,
                                             const std::optional<WindowImuData> &imuData, double gridFactor) const
{
    PointSetSettings pointSetSettings;
    const double gridSize = gridFactor * windowGridSize();
    pointSetSettings.voxelSizes = {static_cast<float>(config_.gridSize1Factor * gridSize),
                                   static_cast<float>(config_.gridSize2Factor * gridSize)};
    pointSetSettings.minPointsPerSet = config_.minNumPointsGauss;
    pointSetSettings.gaussian.planarityExponent = config_.planarityExponent;
    pointSetSettings.numThreads = config_.numThreads;

    std::vector<const LidarScan *> scans;
    for (const LidarScan &scan : window_)
        scans.push_back(&scan);

    std::vector<ImuFactor> imuFactors;
    if (imuData && config_.imuFactorWeightSubmap > 0.0)
        for (const ImuPreintegration &interval : imuData->intervals)
            imuFactors.push_back(makeImuFactor(interval, config_.imuFactorWeightSubmap));

    OptimizerSettings settings;
    settings.maxIterations = config_.numIterSlidingWindowOptim;
    settings.minStepNorm = config_.epsilonSlidingWindowOpt;
    settings.stepScale = imuData ? config_.alphaSlidingWindowImu : config_.alphaSlidingWindowNoImu;
    settings.maxStep = imuData ? config_.maxStepSlidingWindowImu : config_.maxStepSlidingWindowNoImu;

    SlidingWindowProblem problem(trajectory, scans, staticPoints, std::move(imuFactors), config_.gravity(),
                                 config_.timeResolution, pointSetSettings);
    const OptimizationSummary summary = DmsaOptimizer(settings).optimize(problem);
    trajectory.setControlPoses(problem.worldPoses());
    return summary;
}

Eigen::Vector3d DmsaSlam::estimateGravity(const ContinuousTrajectory &trajectory, const WindowImuData &imuData) const
{
    const double duration = trajectory.duration();
    const Pose &first = trajectory.controlPoses().front();
    const Pose &last = trajectory.controlPoses().back();
    const Eigen::Vector3d startVelocity = trajectory.velocityAt(trajectory.startStamp());
    const Eigen::Vector3d displacement = last.translation - first.translation - duration * startVelocity;
    return (first.rotation.transpose() * displacement - imuData.deltaPosition) / (0.5 * duration * duration);
}

void DmsaSlam::updateImuBias(const ContinuousTrajectory &trajectory, const WindowImuData &imuData)
{
    const Pose &first = trajectory.controlPoses().front();
    const Pose &last = trajectory.controlPoses().back();

    // The rotation that is observed by the LiDAR but not by the gyroscope is caused by the bias.
    const Eigen::Vector3d rotationError =
        logSo3(imuData.deltaRotation.transpose() * first.rotation.transpose() * last.rotation);
    gyroscopeBias_ -= config_.gyroBiasGain * rotationError / trajectory.duration();
    gyroscopeBias_ = gyroscopeBias_.cwiseMax(-kMaxGyroscopeBias).cwiseMin(kMaxGyroscopeBias);

    if (config_.accBiasGain > 0.0)
    {
        const Eigen::Vector3d gravityError =
            first.rotation.transpose() * config_.gravity() - estimateGravity(trajectory, imuData);
        accelerometerBias_ += config_.accBiasGain * gravityError;
        accelerometerBias_ = accelerometerBias_.cwiseMax(-kMaxAccelerometerBias).cwiseMin(kMaxAccelerometerBias);
    }
}

void DmsaSlam::addKeyframe(const ContinuousTrajectory &trajectory, const std::optional<WindowImuData> &imuData,
                           bool isConnected)
{
    Keyframe keyframe;
    keyframe.stamp = trajectory.startStamp();
    keyframe.pose = trajectory.controlPoses().front();
    keyframe.gridSize = windowGridSize();
    keyframe.isConnected = isConnected;

    const Pose worldToKeyframe = keyframe.pose.inverse();
    std::vector<Eigen::Vector3f> positions;
    std::vector<int> rings;
    for (const LidarScan &scan : window_)
    {
        for (const LidarPoint &point : scan.points)
        {
            const Pose pointToKeyframe = worldToKeyframe * trajectory.poseAt(point.stamp);
            positions.push_back((pointToKeyframe * point.position.cast<double>()).cast<float>());
            rings.push_back(point.ring);
        }
    }

    VoxelGrouper grouper;
    for (const std::uint32_t index :
         selectRandomPointPerVoxel(positions, keyframe.gridSize, grouper, randomGenerator_))
        keyframe.points.push_back({positions[index], Eigen::Vector3f::Zero(), rings[index]});
    estimateNormals(keyframe.points, kNumNormalNeighbors, config_.numThreads);

    if (imuData)
    {
        const Eigen::Vector3d measuredGravity = estimateGravity(trajectory, *imuData);
        if (std::abs(measuredGravity.norm() - config_.gravityNorm) < config_.gravityOutlierThresh)
            keyframe.measuredGravity = measuredGravity;
    }
    map_.add(std::move(keyframe));
}

float DmsaSlam::overlapRadius() const
{
    return std::max(windowGridSize(), kMinOverlapRadius);
}

int DmsaSlam::limitOptimizationRange(int oldestLinkedId)
{
    const int latestId = map_.size() - 1;
    const int firstRecentId = latestId - kNumRecentKeyframes + 1;
    if (oldestLinkedId >= firstRecentId)
        return oldestLinkedId;
    if (latestId - lastFullOptimizationId_ < kFullOptimizationInterval)
        return firstRecentId;
    lastFullOptimizationId_ = latestId;
    return oldestLinkedId;
}

void DmsaSlam::optimizeKeyframes(int firstId)
{
    if (map_.size() - firstId < 2)
        return;

    std::vector<const Keyframe *> keyframes;
    float gridSize = std::numeric_limits<float>::max();
    for (int id = firstId; id < map_.size(); ++id)
    {
        keyframes.push_back(&map_.at(id));
        gridSize = std::min(gridSize, map_.at(id).gridSize);
    }

    KeyframeProblem problem(keyframes, makeKeyframeProblemSettings(config_, gridSize));
    DmsaOptimizer(makeKeyframeOptimizerSettings(config_)).optimize(problem);

    updateKeyframePoses(firstId, problem.worldPoses());
}

void DmsaSlam::closeLoop(int oldestLinkedId)
{
    const std::optional<std::vector<Pose>> poses = loopClosure_.detectAndOptimize(map_, oldestLinkedId);
    if (!poses)
        return;
    const Eigen::Vector3d previousPosition = map_.latest().pose.translation;
    updateKeyframePoses(0, *poses);
    // Otherwise the next keyframe optimisation would pull the keyframes back to the poses before the correction.
    map_.resetOdometry();
    std::cerr << "[dmsa] Loop closed, correction of the current position: "
              << (map_.latest().pose.translation - previousPosition).norm() << " m\n";
}

void DmsaSlam::updateKeyframePoses(int firstId, const std::vector<Pose> &poses)
{
    const Pose previousPose = map_.latest().pose;
    map_.setPoses(firstId, poses);

    if (!trajectory_)
        return;
    // The sliding window moves rigidly with the new keyframe.
    const Pose correction = map_.latest().pose * previousPose.inverse();
    std::vector<Pose> controlPoses = trajectory_->controlPoses();
    for (Pose &pose : controlPoses)
        pose = correction * pose;
    trajectory_->setControlPoses(controlPoses);
}

} // namespace dmsa
