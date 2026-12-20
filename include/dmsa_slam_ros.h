/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <rosbag/bag.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include "DMSA/DmsaSlam.h"
#include "PointCloudDecoder.h"

/// Reads LiDAR and IMU data from rosbags, runs the SLAM and publishes and saves the results.
class DmsaSlamRos
{
public:
    /// Loads all parameters from the private namespace of the node.
    /// @throws std::invalid_argument if a parameter is invalid
    DmsaSlamRos();

    /// Processes all rosbags and returns afterwards or if ROS is shut down.
    void run();

private:
    void loadParameters();
    /// @return false if the processing was interrupted
    bool processBag(const rosbag::Bag &bag);
    void processBags();

    void handleImu(const sensor_msgs::Imu &message);
    /// Skips damaged messages.
    /// @throws std::runtime_error if the first messages cannot be decoded, e.g. because of a wrong sensor type
    void handlePointCloud(const sensor_msgs::PointCloud2 &message);
    void handleResult(const dmsa::FrameResult &result);

    void publish(const dmsa::FrameResult &result) const;
    void publishMap() const;
    void saveResults() const;

    ros::NodeHandle nodeHandle_{"~"};
    ros::Publisher mapPublisher_, submapPublisher_, posePublisher_, trajectoryPublisher_;

    // parameters of the node
    dmsa::Config config_;
    std::vector<std::string> bagFiles_;
    std::string resultDirectory_;
    std::string lidarTopic_, imuTopic_;
    std::string sensor_ = "hesai";
    double accelerationScale_ = 1.0;
    int saveInterval_ = 200; ///< number of scans between intermediate results, 0 disables them
    bool exitWhenFinished_ = false;

    std::unique_ptr<PointCloudDecoder> decoder_;
    std::unique_ptr<dmsa::DmsaSlam> slam_;

    int numDecodedScans_ = 0;
    int numDamagedScans_ = 0;
    int numProcessedScans_ = 0;
    double processedDuration_ = 0.0; ///< duration of the processed data [s]
    double firstStamp_ = -1.0;
    ros::WallTime startTime_;
};
