#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstdint>
#include <vector>

#include "graph_slam/graph_slam.hpp"

namespace graph_slam
{

    // A 2D occupancy grid stored in the same layout as nav_msgs/OccupancyGrid,
    // so the node can convert it to a ROS message almost 1:1.
    struct GridMap
    {
        double resolution = 0.05;  // meters per cell
        double origin_x = 0.0;     // world-frame x of the bottom-left cell corner
        double origin_y = 0.0;     // world-frame y of the bottom-left cell corner
        uint32_t width = 0;        // number of cells along x
        uint32_t height = 0;       // number of cells along y
        std::vector<int8_t> data;  // -1 unknown, 0 free, 100 occupied
    };

    // Rasterizes a pose graph (node poses + their stored scans) into a single
    // combined occupancy-grid map using ray casting.
    //
    // The node poses are used as-is. This means you get a map from the
    // *current* (un-optimized) graph now, and the exact same rasterizer will
    // produce the optimized map later — ideal for before/after comparison.
    class MapRasterizer
    {
    public:
        explicit MapRasterizer(double resolution = 0.05);

        // Build a map from all nodes of the graph.
        GridMap buildMap(const PoseGraph &graph) const;

        void setResolution(double resolution);
        double resolution() const;

    private:
        double resolution_;
    };

} // namespace graph_slam
