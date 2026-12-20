/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <limits>

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include "DMSA/DmsaOptimizer.h"
#include "DMSA/KeyframeProblem.h"
#include "DMSA/SlidingWindowProblem.h"
#include "TestUtilities.h"

using namespace dmsa;
using dmsa_test::numericGradient;
using dmsa_test::randomVector;

namespace
{

const Eigen::Vector3d kGravity(0.0, 0.0, -9.805);
const Eigen::Vector3d kRoomHalfSize(4.0, 3.0, 1.5);

/// Point on the wall of a room in the sensor frame.
Eigen::Vector3f measure(const Pose &pose, std::mt19937 &generator)
{
    const Eigen::Vector3d direction = randomVector(generator, 1.0).normalized();
    const double distance = dmsa_test::castRayInRoom(pose.translation, pose.rotation * direction, kRoomHalfSize);
    return (distance * direction).cast<float>();
}

struct SlidingWindowScene
{
    ContinuousTrajectory trajectory{100.0, 100.5, 6};
    std::vector<LidarScan> scans;
    std::vector<LidarPoint> staticPoints;
    std::vector<ImuFactor> imuFactors;

    SlidingWindowScene()
    {
        std::mt19937 generator(11);
        const Eigen::Vector3d angularVelocity(0.3, -0.4, 1.0);
        const Eigen::Vector3d velocity(1.0, 0.5, -0.2);
        const Eigen::Vector3d acceleration(0.8, -0.5, 0.3);
        const auto positionAt = [&](double t) -> Eigen::Vector3d { return t * velocity + 0.5 * t * t * acceleration; };
        for (int i = 0; i < 6; ++i)
        {
            const double t = 0.1 * i;
            trajectory.setControlPose(i, Pose(expSo3(t * angularVelocity), positionAt(t)));
        }
        for (int scanId = 0; scanId < 5; ++scanId)
        {
            LidarScan scan;
            scan.gridSize = 0.2f;
            for (int i = 0; i < 800; ++i)
            {
                LidarPoint point;
                point.stamp = 100.0 + 0.1 * scanId + 0.1 * i / 800.0;
                point.ring = i % 16;
                point.position = measure(trajectory.poseAt(point.stamp), generator);
                scan.points.push_back(point);
            }
            scans.push_back(scan);
        }
        for (int i = 0; i < 2000; ++i)
            staticPoints.push_back({measure(Pose(), generator), i % 16, 0.0});

        for (int i = 0; i < 5; ++i)
        {
            ImuPreintegration preintegration(1e-5 * Eigen::Matrix3d::Identity(), 1e-2 * Eigen::Matrix3d::Identity());
            for (int step = 0; step < 100; ++step)
            {
                const double t = 0.1 * i + 0.001 * (step + 0.5);
                preintegration.integrate(angularVelocity,
                                         expSo3(t * angularVelocity).transpose() * (acceleration - kGravity), 0.001);
            }
            imuFactors.push_back(makeImuFactor(preintegration, 0.01));
        }
    }

    SlidingWindowProblem makeProblem(const ContinuousTrajectory &initial, int numThreads = 2) const
    {
        std::vector<const LidarScan *> scanPointers;
        for (const LidarScan &scan : scans)
            scanPointers.push_back(&scan);
        PointSetSettings settings;
        settings.voxelSizes = {0.5f, 1.0f};
        settings.numThreads = numThreads;
        return SlidingWindowProblem(initial, scanPointers, staticPoints, imuFactors, kGravity, 0.001, settings);
    }

    ContinuousTrajectory disturbedTrajectory(double scale) const
    {
        std::mt19937 generator(3);
        ContinuousTrajectory result = trajectory;
        for (int i = 1; i < 6; ++i)
        {
            Pose pose = trajectory.controlPoses()[static_cast<std::size_t>(i)];
            pose.rotation = expSo3(randomVector(generator, scale)) * pose.rotation;
            pose.translation += randomVector(generator, scale);
            result.setControlPose(i, pose);
        }
        return result;
    }
};

std::vector<Keyframe> makeKeyframes(int count)
{
    std::mt19937 generator(17);
    std::vector<Keyframe> keyframes;
    for (int i = 0; i < count; ++i)
    {
        Keyframe keyframe;
        keyframe.gridSize = 0.2f;
        keyframe.pose = Pose(expSo3({0.05 * i, -0.03 * i, 0.3 * i}), {0.5 * i, -0.2 * i, 0.1 * i});
        for (int j = 0; j < 3000; ++j)
        {
            MapPoint point;
            point.position = measure(keyframe.pose, generator);
            const Eigen::Vector3d wallDistance =
                kRoomHalfSize - (keyframe.pose * point.position.cast<double>()).cwiseAbs();
            Eigen::Index axis = 0;
            wallDistance.minCoeff(&axis);
            const Eigen::Vector3d world = keyframe.pose * point.position.cast<double>();
            point.normal = (keyframe.pose.rotation.transpose() *
                            Eigen::Vector3d(-Eigen::Vector3d::Unit(axis) * (world(axis) > 0 ? 1.0 : -1.0)))
                               .cast<float>();
            point.ring = j % 16;
            keyframe.points.push_back(point);
        }
        keyframe.measuredGravity = keyframe.pose.rotation.transpose() * kGravity;
        if (i > 0)
            keyframe.odometryFromPrevious = keyframes.back().pose.inverse() * keyframe.pose;
        keyframes.push_back(keyframe);
    }
    return keyframes;
}

KeyframeProblem makeKeyframeProblem(const std::vector<Keyframe> &keyframes, int numThreads = 2)
{
    std::vector<const Keyframe *> pointers;
    for (const Keyframe &keyframe : keyframes)
        pointers.push_back(&keyframe);
    KeyframeProblemSettings settings;
    settings.pointSets.voxelSizes = {0.4f, 1.0f};
    settings.pointSets.numThreads = numThreads;
    settings.useOdometry = true;
    settings.gravity = kGravity;
    return KeyframeProblem(pointers, settings);
}

void expectConsistentDerivatives(OptimizationProblem &problem, const std::vector<Pose> &evaluationPoses)
{
    problem.setPoses(evaluationPoses); // different from the poses that define the Gaussians
    NormalEquations equations;
    equations.reset(static_cast<int>(problem.poses().size()));
    problem.linearize(equations);
    const Eigen::VectorXd expected = numericGradient(problem);
    ASSERT_GT(expected.norm(), 1.0);
    EXPECT_LT((equations.gradient - expected).norm(), 1e-4 * expected.norm())
        << "analytic: " << equations.gradient.transpose() << "\nnumeric: " << expected.transpose();

    const Eigen::MatrixXd hessian = equations.hessian.selfadjointView<Eigen::Lower>();
    EXPECT_GE(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(hessian).eigenvalues().minCoeff(),
              -1e-6 * hessian.norm());
}

/// Simple convex cost that reports a wrong gradient direction to enforce rejected steps.
class MisleadingProblem : public OptimizationProblem
{
public:
    MisleadingProblem() : poses_(2) {}
    const std::vector<Pose> &poses() const override { return poses_; }
    void setPoses(const std::vector<Pose> &poses) override { poses_ = poses; }
    int buildPointSets() override { return 100; }
    double cost() const override { return 1.0 + poses_[1].translation.squaredNorm(); }
    void linearize(NormalEquations &equations) const override
    {
        equations.hessian.setIdentity();
        equations.gradient.setConstant(gradientValue);
    }
    double gradientValue = 1.0;

private:
    std::vector<Pose> poses_;
};

} // namespace

TEST(SlidingWindowProblem, DerivativesMatchNumericDerivatives)
{
    const SlidingWindowScene scene;
    SlidingWindowProblem problem = scene.makeProblem(scene.disturbedTrajectory(0.02));
    ASSERT_GT(problem.buildPointSets(), 100);
    expectConsistentDerivatives(problem, scene.disturbedTrajectory(0.05).controlPoses());
}

TEST(SlidingWindowProblem, HessianMatchesNumericJacobianOfWhitenedErrors)
{
    // At the poses that define the Gaussians, the second order terms of the rotations are small compared to the
    // Gauss-Newton Hessian, hence the change of the gradient is a good reference.
    const SlidingWindowScene scene;
    SlidingWindowProblem problem = scene.makeProblem(scene.trajectory);
    problem.buildPointSets();
    const std::vector<Pose> poses = problem.poses();
    NormalEquations equations, upper, lower;
    equations.reset(6);
    problem.linearize(equations);
    const Eigen::MatrixXd hessian = equations.hessian.selfadjointView<Eigen::Lower>();
    Eigen::MatrixXd expected(30, 30);
    for (Eigen::Index i = 0; i < 30; ++i)
    {
        const Eigen::VectorXd step = 1e-5 * Eigen::VectorXd::Unit(30, i);
        problem.setPoses(applyIncrement(poses, step));
        upper.reset(6);
        problem.linearize(upper);
        problem.setPoses(applyIncrement(poses, -step));
        lower.reset(6);
        problem.linearize(lower);
        expected.col(i) = (upper.gradient - lower.gradient) / 2e-5;
    }
    EXPECT_LT((hessian - expected).norm(), 0.02 * expected.norm());
}

TEST(SlidingWindowProblem, HessianPredictsCostChange)
{
    const SlidingWindowScene scene;
    SlidingWindowProblem problem = scene.makeProblem(scene.trajectory);
    problem.buildPointSets();
    NormalEquations equations;
    equations.reset(6);
    problem.linearize(equations);
    const double initialCost = problem.cost();
    const Eigen::VectorXd step = 1e-3 * Eigen::VectorXd::Random(30);
    const Eigen::MatrixXd hessian = equations.hessian.selfadjointView<Eigen::Lower>();
    const double expectedChange = 2.0 * equations.gradient.dot(step) + step.dot(hessian * step);
    problem.setPoses(applyIncrement(problem.poses(), step));
    EXPECT_NEAR(problem.cost() - initialCost, expectedChange, 0.05 * std::abs(expectedChange));
}

TEST(SlidingWindowProblem, ImuErrorVanishesForConsistentTrajectory)
{
    SlidingWindowScene scene;
    scene.scans.assign(1, LidarScan());
    scene.staticPoints.clear();
    EXPECT_LT(scene.makeProblem(scene.trajectory).cost(), 1e-3);
    EXPECT_GT(scene.makeProblem(scene.disturbedTrajectory(0.02)).cost(), 1.0);
}

TEST(SlidingWindowProblem, OptimizationRecoversTrajectory)
{
    const SlidingWindowScene scene;
    SlidingWindowProblem problem = scene.makeProblem(scene.disturbedTrajectory(0.04));
    OptimizerSettings settings;
    settings.maxIterations = 30;
    const OptimizationSummary summary = DmsaOptimizer(settings).optimize(problem);
    EXPECT_TRUE(summary.isUsable());
    const std::vector<Pose> result = problem.worldPoses();
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        const Pose &expected = scene.trajectory.controlPoses()[i];
        EXPECT_LT((result[i].translation - expected.translation).norm(), 0.01) << i;
        EXPECT_LT(logSo3(result[i].rotation.transpose() * expected.rotation).norm(), 0.005) << i;
    }
}

TEST(SlidingWindowProblem, ResultDoesNotDependOnNumberOfThreads)
{
    const SlidingWindowScene scene;
    std::vector<std::vector<Pose>> results;
    for (const int numThreads : {1, 4})
    {
        SlidingWindowProblem problem = scene.makeProblem(scene.disturbedTrajectory(0.04), numThreads);
        DmsaOptimizer(OptimizerSettings()).optimize(problem);
        results.push_back(problem.worldPoses());
    }
    for (std::size_t i = 0; i < results[0].size(); ++i)
    {
        EXPECT_EQ(results[0][i].translation, results[1][i].translation);
        EXPECT_EQ(results[0][i].rotation, results[1][i].rotation);
    }
}

TEST(SlidingWindowProblem, IgnoresPointSetsWithoutInformation)
{
    SlidingWindowScene scene;
    scene.scans.resize(1); // a single scan without any static points
    scene.staticPoints.clear();
    EXPECT_EQ(scene.makeProblem(scene.trajectory).buildPointSets(), 0);
}

TEST(KeyframeProblem, DerivativesMatchNumericDerivatives)
{
    const std::vector<Keyframe> keyframes = makeKeyframes(4);
    KeyframeProblem problem = makeKeyframeProblem(keyframes);
    ASSERT_GT(problem.buildPointSets(), 100);
    const Eigen::VectorXd step = 0.02 * Eigen::VectorXd::Random(18);
    expectConsistentDerivatives(problem, applyIncrement(problem.poses(), step));
}

TEST(KeyframeProblem, OptimizationRecoversPosesFarFromTheOrigin)
{
    std::vector<Keyframe> keyframes = makeKeyframes(4);
    const Eigen::Vector3d offset(20000.0, -5000.0, 100.0);
    std::vector<Pose> expected;
    std::mt19937 generator(8);
    for (std::size_t i = 0; i < keyframes.size(); ++i)
    {
        keyframes[i].pose.translation += offset;
        expected.push_back(keyframes[i].pose);
        if (i == 0)
            continue;
        keyframes[i].pose.rotation = expSo3(randomVector(generator, 0.02)) * keyframes[i].pose.rotation;
        keyframes[i].pose.translation += randomVector(generator, 0.05);
    }
    std::vector<const Keyframe *> pointers;
    for (const Keyframe &keyframe : keyframes)
        pointers.push_back(&keyframe);
    KeyframeProblemSettings settings;
    settings.pointSets.voxelSizes = {0.4f, 1.0f};
    KeyframeProblem problem(pointers, settings);
    OptimizerSettings optimizerSettings;
    optimizerSettings.maxIterations = 50;
    DmsaOptimizer(optimizerSettings).optimize(problem);
    const std::vector<Pose> result = problem.worldPoses();
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        EXPECT_LT((result[i].translation - expected[i].translation).norm(), 0.01) << i;
        EXPECT_LT(logSo3(result[i].rotation.transpose() * expected[i].rotation).norm(), 0.005) << i;
    }
}

TEST(KeyframeProblem, IgnoresOdometryAfterTrackingLoss)
{
    // The last two keyframes are displaced, the odometry measurement contains the same error.
    std::vector<Keyframe> keyframes = makeKeyframes(4);
    const Eigen::Vector3d expected = keyframes[2].pose.translation;
    const Eigen::Vector3d error(0.06, -0.05, 0.04);
    keyframes[2].pose.translation += error;
    keyframes[3].pose.translation += error;
    keyframes[2].odometryFromPrevious = keyframes[1].pose.inverse() * keyframes[2].pose;
    keyframes[2].isConnected = false;

    std::vector<const Keyframe *> pointers;
    for (const Keyframe &keyframe : keyframes)
        pointers.push_back(&keyframe);
    KeyframeProblemSettings settings;
    settings.pointSets.voxelSizes = {0.4f, 1.0f};
    settings.useOdometry = true;
    settings.odometryWeight = 1000.0;
    OptimizerSettings optimizerSettings;
    optimizerSettings.maxIterations = 50;
    KeyframeProblem problem(pointers, settings);
    DmsaOptimizer(optimizerSettings).optimize(problem);
    EXPECT_LT((problem.worldPoses()[2].translation - expected).norm(), 0.01);

    problem.setPoses(applyIncrement(problem.poses(), 0.01 * Eigen::VectorXd::Random(18)));
    problem.buildPointSets();
    expectConsistentDerivatives(problem, applyIncrement(problem.poses(), 0.01 * Eigen::VectorXd::Random(18)));
}

TEST(KeyframeProblem, SplitsOppositeNormals)
{
    std::vector<Eigen::Vector3f> normals;
    for (int i = 0; i < 40; ++i)
        normals.push_back(Eigen::Vector3f(0.02f * static_cast<float>(i % 5), 0.0f, i % 3 == 0 ? 1.0f : -1.0f).normalized());
    std::vector<char> isSecondSide;
    ASSERT_TRUE(splitByNormals(normals, isSecondSide));
    for (int i = 0; i < 40; ++i)
        EXPECT_EQ(isSecondSide[static_cast<std::size_t>(i)] == isSecondSide[0], i % 3 == 0) << i;

    normals.assign(20, Eigen::Vector3f::UnitX());
    normals.push_back(Eigen::Vector3f::UnitY());
    EXPECT_FALSE(splitByNormals(normals, isSecondSide));
    EXPECT_FALSE(splitByNormals({}, isSecondSide));
}

TEST(DmsaOptimizer, RestoresPosesAfterRejectedSteps)
{
    MisleadingProblem problem; // starts at the minimum, every step increases the cost
    const OptimizationSummary summary = DmsaOptimizer(OptimizerSettings()).optimize(problem);
    EXPECT_EQ(summary.stopReason, StopReason::NoImprovement);
    EXPECT_EQ(summary.numAcceptedSteps, 0);
    EXPECT_EQ(problem.poses()[1].translation, Eigen::Vector3d::Zero());
    EXPECT_EQ(problem.poses()[1].rotation, Eigen::Matrix3d::Identity());
}

TEST(DmsaOptimizer, DetectsNumericalFailure)
{
    MisleadingProblem problem;
    problem.gradientValue = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(DmsaOptimizer(OptimizerSettings()).optimize(problem).stopReason, StopReason::NumericalFailure);
    EXPECT_EQ(problem.poses()[1].translation, Eigen::Vector3d::Zero());
}

TEST(DmsaOptimizer, RelativeDampingOnlyPenalizesRelativeMotion)
{
    const std::vector<Pose> poses = {Pose(), Pose(Eigen::Matrix3d::Identity(), {1.0, 0.0, 0.0}),
                                     Pose(Eigen::Matrix3d::Identity(), {2.0, 1.0, 0.0})};
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(12, 12);
    addRelativeDamping(poses, 1.0, hessian);
    const Eigen::MatrixXd damping = hessian.selfadjointView<Eigen::Lower>();

    // Rotation of both poses around the second one.
    Eigen::VectorXd step = Eigen::VectorXd::Zero(12);
    const Eigen::Vector3d omega(0.0, 0.0, 0.1);
    step.segment<3>(0) = omega;
    step.segment<3>(6) = omega;
    step.segment<3>(9) = omega.cross(poses[2].translation - poses[1].translation);
    EXPECT_NEAR(step.dot(damping * step), omega.squaredNorm(), 1e-12);
}
