/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <set>
#include <string>
#include <vector>

#include <ros/ros.h>

/// Reads parameters from the private namespace and detects parameters without effect, for example typing errors.
class ParameterReader
{
public:
    explicit ParameterReader(const ros::NodeHandle &nodeHandle) : nodeHandle_(nodeHandle) {}

    /// Overwrites the value if the parameter is set.
    /// @throws std::invalid_argument if the parameter has a wrong type
    template <typename T>
    void read(const std::string &name, T &value)
    {
        knownNames_.insert(name);
        if (nodeHandle_.hasParam(name) && !nodeHandle_.getParam(name, value))
            throw std::invalid_argument("Parameter '" + name + "' has a wrong type");
        ROS_INFO_STREAM(name << ": " << value);
    }

    /// Declares a parameter that is accepted but has no effect.
    void ignore(const std::string &name) { knownNames_.insert(name); }

    /// Names of all parameters in the private namespace that were not read.
    std::vector<std::string> unknownParameters() const;

private:
    ros::NodeHandle nodeHandle_;
    std::set<std::string> knownNames_;
};
