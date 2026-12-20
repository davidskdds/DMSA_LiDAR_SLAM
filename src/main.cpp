/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cstdio>
#include <exception>
#include <iostream>

#include <ros/ros.h>

#include "dmsa_slam_ros.h"

int main(int argc, char *argv[])
{
    // Scripts monitor the progress in log files. Without this, the output is delayed until the buffer is full.
    std::setvbuf(stdout, nullptr, _IOLBF, BUFSIZ);

    ros::init(argc, argv, "dmsa_slam_ros");

    try
    {
        DmsaSlamRos node;
        node.run();
    }
    catch (const std::exception &exception)
    {
        // The destruction of the node has already stopped the logging of ROS.
        std::cerr << "[dmsa] Fatal error: " << exception.what() << std::endl;
        return 1;
    }
    return 0;
}
