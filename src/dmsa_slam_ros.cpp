/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "dmsa_slam_ros.h"

#include <algorithm>
#include <sstream>
#include <stdexcept>

#include <geometry_msgs/PoseStamped.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rosbag/view.h>

#include "ParameterReader.h"

namespace
{

constexpr const char *kWorldFrame = "map";
constexpr double kStandardGravity = 9.80665; ///< [m/s^2]
constexpr int kMapPublishInterval = 20;      ///< [scans]
constexpr int kStatusInterval = 50;          ///< [scans]
constexpr int kMaxDamagedScansAtStart = 10;  ///< more errors are caused by a wrong configuration

std::vector<std::string> splitIntoWords(const std::string &text)
{
    std::istringstream stream(text);
    std::vector<std::string> words;
    for (std::string word; stream >> word;)
        words.push_back(word);
    return words;
}

std_msgs::Header makeHeader(double stamp)
{
    std_msgs::Header header;
    header.frame_id = kWorldFrame;
    header.stamp.fromSec(stamp);
    return header;
}

sensor_msgs::PointCloud2 toMessage(const std::vector<Eigen::Vector3f> &points, double stamp)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(points.size());
    for (const Eigen::Vector3f &point : points)
        cloud.push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(cloud, message);
    message.header = makeHeader(stamp);
    return message;
}

pcl::PointCloud<pcl::PointNormal> toPointCloud(const dmsa::KeyframeMap &map)
{
    pcl::PointCloud<pcl::PointNormal> cloud;
    for (const dmsa::Keyframe &keyframe : map.keyframes())
    {
        const Eigen::Matrix3f rotation = keyframe.pose.rotation.cast<float>();
        for (const dmsa::MapPoint &point : keyframe.points)
        {
            pcl::PointNormal target;
            target.getVector3fMap() = (keyframe.pose * point.position.cast<double>()).cast<float>();
            target.getNormalVector3fMap() = rotation * point.normal;
            cloud.push_back(target);
        }
    }
    return cloud;
}

} // namespace

std::vector<std::string> ParameterReader::unknownParameters() const
{
    const std::string prefix = nodeHandle_.getNamespace() + "/";
    std::vector<std::string> allNames;
    nodeHandle_.getParamNames(allNames);

    std::vector<std::string> result;
    for (const std::string &name : allNames)
        if (name.compare(0, prefix.size(), prefix) == 0 && knownNames_.count(name.substr(prefix.size())) == 0)
            result.push_back(name.substr(prefix.size()));
    return result;
}

DmsaSlamRos::DmsaSlamRos()
{
    loadParameters();
    decoder_ = std::make_unique<PointCloudDecoder>(sensor_);
    slam_ = std::make_unique<dmsa::DmsaSlam>(config_);

    mapPublisher_ = nodeHandle_.advertise<sensor_msgs::PointCloud2>("/dmsa_slam/map", 1);
    submapPublisher_ = nodeHandle_.advertise<sensor_msgs::PointCloud2>("/dmsa_slam/submap", 1);
    posePublisher_ = nodeHandle_.advertise<geometry_msgs::PoseStamped>("/dmsa_slam/pose", 1);
    trajectoryPublisher_ = nodeHandle_.advertise<sensor_msgs::PointCloud2>("/dmsa_slam/traj", 1);
}

void DmsaSlamRos::loadParameters()
{
    ParameterReader reader(nodeHandle_);

    std::string bagFiles;
    reader.read("bag_dirs", bagFiles);
    bagFiles_ = splitIntoWords(bagFiles);
    reader.read("result_dir", resultDirectory_);
    reader.read("save_interval", saveInterval_);
    reader.read("exit_when_finished", exitWhenFinished_);
    reader.read("sensor", sensor_);
    reader.read("lidar_topic", lidarTopic_);
    reader.read("imu_topic", imuTopic_);
    bool isAccelerationInG = false;
    reader.read("acceleration_in_g", isAccelerationInG);
    accelerationScale_ = isAccelerationInG ? kStandardGravity : 1.0;

    reader.read("num_threads", config_.numThreads);
    int randomSeed = static_cast<int>(config_.randomSeed);
    reader.read("random_seed", randomSeed);
    config_.randomSeed = static_cast<std::uint32_t>(randomSeed);

    reader.read("max_num_points_per_scan", config_.maxNumPointsPerScan);
    reader.read("min_grid_size", config_.minGridSize);
    reader.read("min_distance_ds", config_.minDistanceDs);
    reader.read("min_dist", config_.minDist);
    reader.read("max_dist", config_.maxDist);

    Eigen::Quaterniond imuToLidarRotation = Eigen::Quaterniond::Identity();
    reader.read("q_x", imuToLidarRotation.x());
    reader.read("q_y", imuToLidarRotation.y());
    reader.read("q_z", imuToLidarRotation.z());
    reader.read("q_w", imuToLidarRotation.w());
    dmsa::Pose imuToLidar;
    reader.read("t_x", imuToLidar.translation.x());
    reader.read("t_y", imuToLidar.translation.y());
    reader.read("t_z", imuToLidar.translation.z());
    imuToLidar.rotation = imuToLidarRotation.normalized().toRotationMatrix();
    config_.lidarToImu = imuToLidar.inverse();

    reader.read("num_clouds_submap", config_.numCloudsSubmap);
    reader.read("num_control_poses", config_.numControlPoses);
    reader.read("dt_res", config_.timeResolution);
    reader.read("max_scan_gap", config_.maxScanGap);
    reader.read("min_num_points_gauss", config_.minNumPointsGauss);
    reader.read("num_iter_sliding_window_optim", config_.numIterSlidingWindowOptim);
    reader.read("alpha_sliding_window_imu", config_.alphaSlidingWindowImu);
    reader.read("alpha_sliding_window_no_imu", config_.alphaSlidingWindowNoImu);
    reader.read("max_step_sliding_window_imu", config_.maxStepSlidingWindowImu);
    reader.read("max_step_sliding_window_no_imu", config_.maxStepSlidingWindowNoImu);
    reader.read("epsilon_sliding_window_opt", config_.epsilonSlidingWindowOpt);

    reader.read("use_imu", config_.useImu);
    reader.read("timeshift_lidar2imu", config_.timeshiftLidar2Imu);
    reader.read("sigma_gyr", config_.sigmaGyr);
    reader.read("sigma_acc", config_.sigmaAcc);
    reader.read("imu_factor_weight_submap", config_.imuFactorWeightSubmap);
    reader.read("gyro_bias_gain", config_.gyroBiasGain);
    reader.read("acc_bias_gain", config_.accBiasGain);
    reader.read("gravity_norm", config_.gravityNorm);

    reader.read("dist_new_keyframe", config_.distNewKeyframe);
    reader.read("min_overlap_new_keyframe", config_.minOverlapNewKeyframe);
    reader.read("min_tracking_overlap", config_.minTrackingOverlap);
    reader.read("closest_k_keyframes_as_static_points", config_.closestKKeyframesAsStaticPoints);
    reader.read("dist_static_points_keyframe", config_.distStaticPointsKeyframe);
    reader.read("last_n_keyframes_for_optim", config_.lastNKeyframesForOptim);

    reader.read("optimize_sliding_window_keyframes", config_.optimizeSlidingWindowKeyframes);
    reader.read("min_num_points_gauss_key", config_.minNumPointsGaussKey);
    reader.read("num_iter_keyframe_optim", config_.numIterKeyframeOptim);
    reader.read("alpha_keyframe_optim", config_.alphaKeyframeOptim);
    reader.read("max_step_keyframe_optim", config_.maxStepKeyframeOptim);
    reader.read("epsilon_keyframe_opt", config_.epsilonKeyframeOpt);
    reader.read("use_gravity_term_in_keyframe_opt", config_.useGravityTermInKeyframeOpt);
    reader.read("balancing_factor_gravity", config_.balancingFactorGravity);
    reader.read("gravity_outlier_thresh", config_.gravityOutlierThresh);
    reader.read("use_odometry_term_in_keyframe_opt", config_.useOdometryTermInKeyframeOpt);
    reader.read("balancing_factor_odometry", config_.balancingFactorOdometry);

    reader.read("use_loop_closure", config_.useLoopClosure);
    reader.read("loop_search_radius", config_.loopSearchRadius);
    reader.read("loop_min_overlap", config_.loopMinOverlap);
    reader.read("optimize_keyframes_after_loop_closure", config_.optimizeKeyframesAfterLoopClosure);

    reader.read("use_global_optimization", config_.useGlobalOptimization);

    reader.read("grid_size_1_factor", config_.gridSize1Factor);
    reader.read("grid_size_2_factor", config_.gridSize2Factor);
    reader.read("planarity_exponent", config_.planarityExponent);

    for (const std::string &name : reader.unknownParameters())
        ROS_WARN_STREAM("Parameter '" << name << "' is unknown and has no effect");

    if (bagFiles_.empty())
        throw std::invalid_argument("Parameter 'bag_dirs' does not contain a rosbag");
    if (resultDirectory_.empty())
        throw std::invalid_argument("Parameter 'result_dir' is not set");
    if (config_.useImu && imuTopic_.empty())
        throw std::invalid_argument("Parameter 'imu_topic' is required if 'use_imu' is true");
}

void DmsaSlamRos::run()
{
    startTime_ = ros::WallTime::now();
    try
    {
        processBags();
    }
    catch (...)
    {
        saveResults();
        throw;
    }

    if (numProcessedScans_ == 0)
        ROS_ERROR("No pose was estimated, check the topics and the sensor type");
    saveResults();

    // The results are already saved, hence nothing is lost if the node is stopped in the meantime.
    if (config_.useGlobalOptimization && numProcessedScans_ > 0 && ros::ok())
    {
        ROS_INFO("Global optimization of all keyframes . . .");
        const ros::WallTime start = ros::WallTime::now();
        if (slam_->optimizeMap())
            saveResults();
        else
            ROS_WARN("Global optimization failed, the map is not changed");
        ROS_INFO_STREAM("Global optimization took " << (ros::WallTime::now() - start).toSec() << " s");
    }
    publishMap();
    ROS_INFO("Processing of rosbags/s finished . . .");

    // Keep the node alive, so that the map can be inspected in RViz.
    if (!exitWhenFinished_)
        ros::spin();
}

void DmsaSlamRos::processBags()
{
    for (const std::string &bagFile : bagFiles_)
    {
        ROS_INFO_STREAM("Processing " << bagFile);
        rosbag::Bag bag;
        try
        {
            bag.open(bagFile, rosbag::bagmode::Read);
        }
        catch (const rosbag::BagException &exception)
        {
            ROS_ERROR_STREAM("Rosbag " << bagFile << " cannot be opened: " << exception.what());
            break;
        }
        if (!processBag(bag))
            break;
    }

    if (const auto result = slam_->finish())
        handleResult(*result);
}

bool DmsaSlamRos::processBag(const rosbag::Bag &bag)
{
    std::vector<std::string> topics = {lidarTopic_};
    if (config_.useImu)
        topics.push_back(imuTopic_);

    // Reading a damaged file throws an exception.
    try
    {
        rosbag::View view(bag, rosbag::TopicQuery(topics));
        for (const rosbag::MessageInstance &message : view)
        {
            if (!ros::ok())
                return false;
            try
            {
                if (const auto imuMessage = message.instantiate<sensor_msgs::Imu>())
                    handleImu(*imuMessage);
                else if (const auto cloudMessage = message.instantiate<sensor_msgs::PointCloud2>())
                    handlePointCloud(*cloudMessage);
                else
                    ROS_WARN_STREAM_ONCE("Messages of type " << message.getDataType() << " are not supported");
            }
            catch (const ros::serialization::StreamOverrunException &exception)
            {
                ROS_WARN_STREAM("Message on " << message.getTopic() << " is skipped: " << exception.what());
            }
        }
    }
    catch (const ros::Exception &exception)
    {
        ROS_ERROR_STREAM("Rosbag " << bag.getFileName() << " is damaged, the rest is skipped: " << exception.what());
    }
    return true;
}

void DmsaSlamRos::handleImu(const sensor_msgs::Imu &message)
{
    dmsa::ImuSample sample;
    sample.stamp = message.header.stamp.toSec();
    sample.acceleration = accelerationScale_ * Eigen::Vector3d(message.linear_acceleration.x,
                                                               message.linear_acceleration.y,
                                                               message.linear_acceleration.z);
    sample.angularVelocity =
        Eigen::Vector3d(message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);
    slam_->addImuMeasurement(sample);
}

void DmsaSlamRos::handlePointCloud(const sensor_msgs::PointCloud2 &message)
{
    std::optional<dmsa::LidarScan> scan;
    try
    {
        scan = decoder_->decode(message);
        ++numDecodedScans_;
    }
    catch (const std::runtime_error &exception)
    {
        ++numDamagedScans_;
        if (numDecodedScans_ == 0 && numDamagedScans_ >= kMaxDamagedScansAtStart)
            throw;
        ROS_WARN_STREAM("Point cloud is skipped: " << exception.what());
    }
    if (!scan)
        return;
    if (const auto result = slam_->addScan(std::move(*scan)))
        handleResult(*result);
    ros::spinOnce();
}

void DmsaSlamRos::handleResult(const dmsa::FrameResult &result)
{
    ++numProcessedScans_;
    if (firstStamp_ < 0.0)
        firstStamp_ = result.stamp;
    processedDuration_ = result.stamp - firstStamp_;

    if (!result.isTracking)
        ROS_WARN_STREAM("Unreliable registration at " << processedDuration_ << " s, overlap: " << result.overlap);
    if (numProcessedScans_ % kStatusInterval == 0)
    {
        const double elapsed = (ros::WallTime::now() - startTime_).toSec();
        ROS_INFO_STREAM("Processed " << processedDuration_ << " s (real-time factor " << processedDuration_ / elapsed
                                     << "), keyframes: " << slam_->map().size() << ", overlap: " << result.overlap
                                     << ", point sets: " << result.optimization.numPointSets);
    }

    publish(result);
    if (numProcessedScans_ % kMapPublishInterval == 0)
        publishMap();
    if (saveInterval_ > 0 && numProcessedScans_ % saveInterval_ == 0)
        saveResults();
}

void DmsaSlamRos::publish(const dmsa::FrameResult &result) const
{
    if (submapPublisher_.getNumSubscribers() > 0)
        submapPublisher_.publish(toMessage(slam_->windowPoints(), result.stamp));
    if (trajectoryPublisher_.getNumSubscribers() > 0)
        trajectoryPublisher_.publish(toMessage({result.pose.translation.cast<float>()}, result.stamp));

    const Eigen::Quaterniond rotation(result.pose.rotation);
    geometry_msgs::PoseStamped message;
    message.header = makeHeader(result.stamp);
    message.pose.position.x = result.pose.translation.x();
    message.pose.position.y = result.pose.translation.y();
    message.pose.position.z = result.pose.translation.z();
    message.pose.orientation.x = rotation.x();
    message.pose.orientation.y = rotation.y();
    message.pose.orientation.z = rotation.z();
    message.pose.orientation.w = rotation.w();
    posePublisher_.publish(message);
}

void DmsaSlamRos::publishMap() const
{
    if (mapPublisher_.getNumSubscribers() == 0)
        return;
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(toPointCloud(slam_->map()), message);
    message.header.frame_id = kWorldFrame;
    mapPublisher_.publish(message);
}

void DmsaSlamRos::saveResults() const
{
    // Do not overwrite previous results with empty files.
    if (numProcessedScans_ == 0)
        return;
    try
    {
        dmsa::writeTumFile(resultDirectory_ + "/Poses.txt", slam_->trajectory());
        const pcl::PointCloud<pcl::PointNormal> cloud = toPointCloud(slam_->map());
        if (!cloud.empty())
            pcl::io::savePCDFileBinary(resultDirectory_ + "/PointCloud.pcd", cloud);
    }
    catch (const std::exception &exception)
    {
        ROS_ERROR_STREAM("Results cannot be saved: " << exception.what());
    }
}
