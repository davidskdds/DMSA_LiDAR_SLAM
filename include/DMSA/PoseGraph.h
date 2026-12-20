/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <vector>

#include "DMSA/Geometry.h"

namespace dmsa
{

/// Measured pose of one node relative to another one.
struct PoseGraphEdge
{
    int from = 0;
    int to = 0;
    Pose measurement; ///< pose of "to" in the frame of "from"
    double rotationDeviation = 0.01;    ///< [rad]
    double translationDeviation = 0.01; ///< [m]
};

/// Minimises the errors of all edges with a sparse Levenberg-Marquardt algorithm. The first pose is fixed.
/// @return false if the optimisation failed. The poses are not changed in this case.
/// @throws std::invalid_argument if an edge refers to a pose that does not exist
bool optimizePoseGraph(const std::vector<PoseGraphEdge> &edges, std::vector<Pose> &poses, int maxIterations = 30);

/// Sum of the squared normalised errors of all edges.
double poseGraphCost(const std::vector<PoseGraphEdge> &edges, const std::vector<Pose> &poses);

} // namespace dmsa
