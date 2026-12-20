/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <algorithm>
#include <cstddef>

namespace dmsa
{

/// Calls function(i) for all i in [0, count) with a static schedule. The function must not throw.
template <typename Function>
void parallelFor(std::size_t count, int numThreads, const Function &function)
{
    const auto signedCount = static_cast<std::ptrdiff_t>(count);
#pragma omp parallel for schedule(static) num_threads(numThreads) if (numThreads > 1 && signedCount > 1)
    for (std::ptrdiff_t i = 0; i < signedCount; ++i)
        function(static_cast<std::size_t>(i));
}

/// Number of work packages. It does not depend on the number of threads, so that sums over packages are
/// bitwise reproducible on every machine.
constexpr std::size_t kNumWorkPackages = 32;

/// Calls function(packageId, begin, end) for consecutive ranges that cover [0, count). The function must not throw.
template <typename Function>
void parallelForPackages(std::size_t count, int numThreads, const Function &function)
{
    const std::size_t packageSize = (count + kNumWorkPackages - 1) / kNumWorkPackages;
    const auto numPackages = static_cast<std::ptrdiff_t>(kNumWorkPackages);
#pragma omp parallel for schedule(dynamic, 1) num_threads(numThreads) if (numThreads > 1 && count > 1)
    for (std::ptrdiff_t packageId = 0; packageId < numPackages; ++packageId)
    {
        const std::size_t begin = std::min(count, static_cast<std::size_t>(packageId) * packageSize);
        const std::size_t end = std::min(count, begin + packageSize);
        if (begin < end)
            function(static_cast<std::size_t>(packageId), begin, end);
    }
}

} // namespace dmsa
