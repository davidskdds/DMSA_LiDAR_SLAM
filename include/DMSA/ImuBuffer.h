/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <deque>
#include <optional>

#include <Eigen/Core>

namespace dmsa
{

struct ImuSample
{
    double stamp = 0.0;                                         ///< [s]
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();    ///< specific force [m/s^2]
    Eigen::Vector3d angularVelocity = Eigen::Vector3d::Zero(); ///< [rad/s]
};

/// Mean and spread of the measurements in a time interval.
struct ImuStatistics
{
    int numSamples = 0;
    Eigen::Vector3d meanAcceleration = Eigen::Vector3d::Zero();
    Eigen::Vector3d meanAngularVelocity = Eigen::Vector3d::Zero();
    double angularVelocityDeviation = 0.0; ///< norm of the per-axis standard deviations [rad/s]
    double accelerationDeviation = 0.0;    ///< norm of the per-axis standard deviations [m/s^2]
};

/// Chronologically sorted buffer of raw IMU measurements.
class ImuBuffer
{
public:
    explicit ImuBuffer(std::size_t capacity = 10000) : capacity_(capacity) {}

    /// Adds a measurement. Measurements that are not finite or not newer than the latest one are rejected. If the time
    /// jumps back permanently, the measurements with stamps from the future are removed instead.
    /// @return true if the measurement was added
    bool add(const ImuSample &sample);

    /// Linearly interpolated measurement.
    /// @return empty if the closest measurement is further away than maxTimeDifference
    std::optional<ImuSample> interpolate(double stamp, double maxTimeDifference) const;

    /// Statistics of all measurements in [from, to].
    ImuStatistics statistics(double from, double to) const;

    /// Median time between the latest measurements or 0 if it is unknown. It is not affected by gaps.
    double medianSamplePeriod() const;

    bool empty() const { return samples_.empty(); }
    std::size_t size() const { return samples_.size(); }
    const ImuSample &oldest() const { return samples_.front(); }
    const ImuSample &latest() const { return samples_.back(); }

private:
    std::deque<ImuSample>::const_iterator firstNotBefore(double stamp) const;

    std::size_t capacity_;
    std::deque<ImuSample> samples_;
    std::optional<ImuSample> jumpCandidate_; ///< rejected measurement that could be the beginning of a jump in time
};

} // namespace dmsa
