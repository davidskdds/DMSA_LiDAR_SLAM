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
#include <vector>

namespace dmsa
{

namespace
{

/// Older measurements are either delayed or the beginning of a jump in time [s].
constexpr double kMinTimeJump = 1.0;
/// Number of latest intervals for the sample period.
constexpr std::size_t kMaxNumIntervals = 1000;

} // namespace

bool ImuBuffer::add(const ImuSample &sample)
{
    if (!std::isfinite(sample.stamp) || !sample.acceleration.allFinite() || !sample.angularVelocity.allFinite())
        return false;
    if (!samples_.empty() && sample.stamp <= samples_.back().stamp)
    {
        if (samples_.back().stamp - sample.stamp < kMinTimeJump)
            return false;

        // Either this stamp is corrupt or the buffer contains stamps from the future, for example a single corrupt one
        // or a later recording. The second case is confirmed by a second consistent measurement.
        const bool isConfirmed = jumpCandidate_ && sample.stamp > jumpCandidate_->stamp &&
                                 sample.stamp - jumpCandidate_->stamp < kMinTimeJump;
        if (!isConfirmed)
        {
            jumpCandidate_ = sample;
            return false;
        }
        while (!samples_.empty() && samples_.back().stamp >= jumpCandidate_->stamp)
            samples_.pop_back();
        samples_.push_back(*jumpCandidate_);
    }
    jumpCandidate_.reset();

    samples_.push_back(sample);
    while (samples_.size() > capacity_)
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

double ImuBuffer::medianSamplePeriod() const
{
    if (samples_.size() < 2)
        return 0.0;
    std::vector<double> intervals(std::min(samples_.size() - 1, kMaxNumIntervals));
    for (std::size_t i = 0; i < intervals.size(); ++i)
    {
        const std::size_t index = samples_.size() - 1 - i;
        intervals[i] = samples_[index].stamp - samples_[index - 1].stamp;
    }
    const auto middle = intervals.begin() + static_cast<std::ptrdiff_t>(intervals.size() / 2);
    std::nth_element(intervals.begin(), middle, intervals.end());
    return *middle;
}

} // namespace dmsa
