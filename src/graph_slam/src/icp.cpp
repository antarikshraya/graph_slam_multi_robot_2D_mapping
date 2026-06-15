// test_kiss_icp_2d.cpp
#include "icp.hpp"

#include <cmath>
#include <cstdio>
#include <random>

using namespace icp;

static int failures = 0;
static void check(bool cond, const char *msg)
{
    std::printf("[%s] %s\n", cond ? "PASS" : "FAIL", msg);
    if (!cond)
        ++failures;
}

// Build a structured 2D scene (walls of a room) so geometry is constrained.
static PointCloud2D MakeRoom()
{
    PointCloud2D pts;
    for (double v = -5.0; v <= 5.0; v += 0.05)
    {
        pts.emplace_back(v, -5.0); // bottom wall
        pts.emplace_back(v, 5.0);  // top wall
        pts.emplace_back(-5.0, v); // left wall
        pts.emplace_back(5.0, v);  // right wall
    }
    pts.emplace_back(1.3, 0.7); // a couple of interior features
    pts.emplace_back(-2.1, 3.4);
    return pts;
}

int main()
{
    // --- SE2 algebra ---
    {
        SE2 a(1.0, 2.0, M_PI / 6.0);
        SE2 id = a * a.inverse();
        check(std::abs(id.x) < 1e-9 && std::abs(id.y) < 1e-9 &&
                  std::abs(id.theta) < 1e-9,
              "SE2 inverse composes to identity");

        Vector2 p(3.0, -1.0);
        Vector2 mapped = a * p;
        Vector2 back = a.inverse() * mapped;
        check((back - p).norm() < 1e-9, "SE2 transform round-trips a point");
    }

    // --- Recover a known transform via scan-to-scan registration ---
    {
        const PointCloud2D source = MakeRoom();
        const SE2 T_true(0.35, -0.20, 0.12); // ~0.4 m, ~7 deg
        PointCloud2D target;
        target.reserve(source.size());
        for (const auto &p : source)
            target.push_back(T_true * p);

        KissICP2D icp; // default config
        RegistrationResult res = icp.RegisterScans(source, target);

        std::printf("  recovered: x=%.4f y=%.4f th=%.4f (true %.4f %.4f %.4f), "
                    "iters=%d rmse=%.4f corr=%d\n",
                    res.transform.x, res.transform.y, res.transform.theta,
                    T_true.x, T_true.y, T_true.theta, res.iterations, res.rmse,
                    res.correspondences);

        check(res.converged, "scan-to-scan converged");
        check(std::abs(res.transform.x - T_true.x) < 0.03, "x within 3 cm");
        check(std::abs(res.transform.y - T_true.y) < 0.03, "y within 3 cm");
        check(std::abs(res.transform.theta - T_true.theta) < 0.02, "theta within ~1 deg");
        check(res.information(0, 0) > 0.0, "information matrix populated");
    }

    // --- Sequential odometry: drive a known trajectory, check accumulation ---
    {
        KissICP2D icp;
        const PointCloud2D world = MakeRoom();

        SE2 robot;                       // ground-truth pose
        const SE2 step(0.10, 0.0, 0.03); // constant motion per frame
        icp.ProcessScan(world);          // first scan at origin

        for (int k = 0; k < 20; ++k)
        {
            robot = robot * step;
            // Scan seen from the robot = world points expressed in the robot frame.
            PointCloud2D scan;
            scan.reserve(world.size());
            const SE2 robot_inv = robot.inverse();
            for (const auto &p : world)
                scan.push_back(robot_inv * p);
            icp.ProcessScan(scan);
        }

        const SE2 est = icp.pose();
        std::printf("  odom estimate: x=%.4f y=%.4f th=%.4f | truth x=%.4f y=%.4f th=%.4f\n",
                    est.x, est.y, est.theta, robot.x, robot.y, robot.theta);
        check((est.translation() - robot.translation()).norm() < 0.10,
              "sequential odometry tracks position within 10 cm over 20 frames");
        check(std::abs(NormalizeAngle(est.theta - robot.theta)) < 0.05,
              "sequential odometry tracks heading within ~3 deg");
    }

    // --- Robustness: Gaussian noise + gross outliers (dynamic objects) ---
    {
        const PointCloud2D source = MakeRoom();
        const SE2 T_true(0.25, 0.15, -0.08);
        std::mt19937 rng(42);
        std::normal_distribution<double> noise(0.0, 0.01); // 1 cm sensor noise
        std::uniform_real_distribution<double> outlier(-4.0, 4.0);

        PointCloud2D target;
        target.reserve(source.size());
        for (const auto &p : source)
        {
            Vector2 tp = T_true * p;
            tp.x() += noise(rng);
            tp.y() += noise(rng);
            target.push_back(tp);
        }
        for (int i = 0; i < 60; ++i) // ~25% spurious points (a passing person, etc.)
            target.emplace_back(outlier(rng), outlier(rng));

        KissICP2D icp;
        RegistrationResult res = icp.RegisterScans(source, target);
        std::printf("  noisy recovered: x=%.4f y=%.4f th=%.4f (true %.4f %.4f %.4f) rmse=%.4f\n",
                    res.transform.x, res.transform.y, res.transform.theta, T_true.x,
                    T_true.y, T_true.theta, res.rmse);
        check((res.transform.translation() - T_true.translation()).norm() < 0.05,
              "robust to 25% outliers: translation within 5 cm");
        check(std::abs(NormalizeAngle(res.transform.theta - T_true.theta)) < 0.03,
              "robust to 25% outliers: heading within ~1.7 deg");
    }

    std::printf("\n%s (%d failure%s)\n", failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED",
                failures, failures == 1 ? "" : "s");
    return failures == 0 ? 0 : 1;
}