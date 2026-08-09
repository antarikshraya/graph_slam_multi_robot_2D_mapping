#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <cstdint>

namespace graph_slam
{

    struct PoseNode
    {
        // Global pose — the variable the back-end optimises.
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();

        // Raw 2D scan stored so we can:
        //   (a) scan-match against it at loop-closure time
        //   (b) re-render the map after pose correction
        std::vector<Eigen::Vector2d> scan_points;
    };

    struct PoseEdge
    {
        // Which two nodes this constraint connects.
        uint32_t from = 0; // i
        uint32_t to = 0;   // j  (to > from for odometry; any pair for loop closure)

        // z_ij : relative transform — the virtual measurement.
        Eigen::Isometry3d relative_transform = Eigen::Isometry3d::Identity();

        // Omega_ij : information matrix (x, y, z, roll, pitch, yaw).
        Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Identity();

        enum class Type : uint8_t
        {
            Odometry,
            ScanMatching,
            LoopClosure
        } type = Type::Odometry;
    };

    class PoseGraph
    {
    public:
        uint32_t addNode(const Eigen::Isometry3d &pose, std::vector<Eigen::Vector2d> scan);

        // Add any edge between two existing node indices.
        void addEdge(uint32_t from, uint32_t to, const Eigen::Isometry3d &relative_transform,
                     const Eigen::Matrix<double, 6, 6> &information, PoseEdge::Type type = PoseEdge::Type::Odometry);

        PoseNode &node(uint32_t i);
        const PoseNode &node(uint32_t i) const;

        std::vector<PoseNode> &nodes();
        const std::vector<PoseNode> &nodes() const;

        std::vector<PoseEdge> &edges();
        const std::vector<PoseEdge> &edges() const;

        uint32_t numNodes() const;
        uint32_t numEdges() const;

        uint32_t latestNodeIndex() const;

    private:
        std::vector<PoseNode> nodes_;
        std::vector<PoseEdge> edges_;
    };

} // namespace graph_slam