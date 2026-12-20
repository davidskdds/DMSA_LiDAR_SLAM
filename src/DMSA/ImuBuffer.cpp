/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/ImuBuffer.h"

#include <algorithm>
#include <cmath>

namespace dmsa
{

bool ImuBuffer::add(const ImuSample &sample)
{
    if (!std::isfinite(sample.stamp) || !sample.acceleration.allFinite() || !sample.angularVelocity.allFinite())
        return false;
    if (!samples_.empty() && sample.stamp <= samples_.back().stamp)
        return false;

    samples_.push_back(sample);
    if (samples_.size() > capacity_)
        samples_.pop_front();
    return true;
}

std::deque<ImuSample>::const_iterator ImuBuffer::firstNotBefore(double stamp) const
{
    return std::lower_bound(samples_.begin(), samples_.end(), stamp,
                            [](const ImuSample &sample, double value) { return sample.stamp < value; });
}

std::optional<ImuSample> ImuBuffer::interpolate(double stamp, double maxTimeDifference) const
{
    if (samples_.empty())
        return std::nullopt;

    const auto next = firstNotBefore(stamp);
    if (next == samples_.begin() || next == samples_.end())
    {
        // outside of the buffered interval: hold the closest measurement
        const ImuSample &closest = next == samples_.end() ? samples_.back() : samples_.front();
        if (std::abs(closest.stamp - stamp) > maxTimeDifference)
            return std::nullopt;
        return ImuSample{stamp, closest.acceleration, closest.angularVelocity};
    }

    const ImuSample &after = *next;
    const ImuSample &before = *std::prev(next);
    if (std::min(after.stamp - stamp, stamp - before.stamp) > maxTimeDifference)
        return std::nullopt;

    const double ratio = (stamp - before.stamp) / (after.stamp - before.stamp);
    return ImuSample{stamp, before.acceleration + ratio * (after.acceleration - before.acceleration),
                     before.angularVelocity + ratio * (after.angularVelocity - before.angularVelocity)};
}

ImuStatistics ImuBuffer::statistics(double from, double to) const
{
    ImuStatistics result;
    const auto begin = firstNotBefore(from);

    for (auto it = begin; it != samples_.end() && it->stamp <= to; ++it)
    {
        ++result.numSamples;
        result.meanAcceleration += it->acceleration;
        result.meanAngularVelocity += it->angularVelocity;
    }
    if (result.numSamples == 0)
        return result;
    result.meanAcceleration /= result.numSamples;
    result.meanAngularVelocity /= result.numSamples;

    double squaredAngularVelocity = 0.0;
    double squaredAcceleration = 0.0;
    for (auto it = begin; it != samples_.end() && it->stamp <= to; ++it)
    {
        squaredAngularVelocity += (it->angularVelocity - result.meanAngularVelocity).squaredNorm();
        squaredAcceleration += (it->acceleration - result.meanAcceleration).squaredNorm();
    }
    result.angularVelocityDeviation = std::sqrt(squaredAngularVelocity / result.numSamples);
    result.accelerationDeviation = std::sqrt(squaredAcceleration / result.numSamples);
    return result;
}

double ImuBuffer::meanSamplePeriod() const
{
    if (samples_.size() < 2)
        return 0.0;
    return (samples_.back().stamp - samples_.front().stamp) / static_cast<double>(samples_.size() - 1);
}

} // namespace dmsa
