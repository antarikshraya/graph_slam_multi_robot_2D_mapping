#include "graph_slam/map.hpp"

#include <iostream>

#include <algorithm>
#include <cmath>
#include <limits>

namespace graph_slam
{
    // Log-odds increments (values chosen to look reasonable in RViz).
    constexpr float kLogOccupied = 1.386f; // log(0.8 / 0.2)
    constexpr float kLogFree = -1.386f;    // log(0.2 / 0.8)
    constexpr float kLogClamp = 4.0f;      // avoid log-odds saturation

    /**
     * @brief Visits every cell on the line from (x0, y0) to (x1, y1), inclusive.
     * @param x0 Starting x coordinate.
     * @param y0 Starting y coordinate.
     * @param x1 Ending x coordinate.
     * @param y1 Ending y coordinate.
     * @param visit Function to call for each visited cell.
     */
    template <typename Fn>
    void bresenham(int x0, int y0, int x1, int y1, Fn &&visit)
    {
        const int dx = std::abs(x1 - x0);
        const int dy = std::abs(y1 - y0);
        const int sx = x0 < x1 ? 1 : -1;
        const int sy = y0 < y1 ? 1 : -1;
        int err = dx - dy;
        int x = x0, y = y0;

        const int max_steps = dx + dy + 1;
        for (int step = 0; step < max_steps; ++step)
        {
            visit(x, y);
            if (x == x1 && y == y1)
            {
                return;
            }
            const int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y += sy;
            }
        }
    }

    /**
     * @brief Converts a world coordinate to a grid cell coordinate.
     * @param wx World x coordinate.
     * @param wy World y coordinate.
     * @param resolution Grid resolution.
     * @param origin_x Grid origin x coordinate.
     * @param origin_y Grid origin y coordinate.
     * @param width Grid width.
     * @param height Grid height.
     * @param cx Output grid x coordinate.
     * @param cy Output grid y coordinate.
     * @return True if the world coordinate is within the grid bounds, false otherwise.
     */
    bool worldToCell(double wx, double wy, double resolution, double origin_x, double origin_y, uint32_t width, uint32_t height, int &cx, int &cy)
    {
        const long ix = static_cast<long>(std::floor((wx - origin_x) / resolution));
        const long iy = static_cast<long>(std::floor((wy - origin_y) / resolution));
        if (ix < 0 || iy < 0 || static_cast<unsigned long>(ix) >= width || static_cast<unsigned long>(iy) >= height)
        {
            return false;
        }
        cx = static_cast<int>(ix);
        cy = static_cast<int>(iy);
        return true;
    }

    MapRasterizer::MapRasterizer(double resolution) : resolution_(resolution) {}

    void MapRasterizer::setResolution(double resolution) { resolution_ = resolution; }
    double MapRasterizer::resolution() const { return resolution_; }

    /**
     * @brief Builds a grid map from the given pose graph.
     * @param graph The pose graph containing nodes with poses and scans.
     * @return A GridMap representing the rasterized occupancy grid.
     */
    GridMap MapRasterizer::buildMap(const PoseGraph &graph) const
    {
        const std::vector<graph_slam::PoseNode> &nodes = graph.nodes();
        GridMap map_output;
        map_output.resolution = resolution_;

        if (nodes.empty())
        {
            map_output.width = 0;
            map_output.height = 0;
            return map_output;
        }

        // To limit range limits and keep map expanding dynamically
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();

        auto include = [&](double wx, double wy)
        {
            min_x = std::min(min_x, wx);
            min_y = std::min(min_y, wy);
            max_x = std::max(max_x, wx);
            max_y = std::max(max_y, wy);
        };

        for (const auto &node : nodes)
        {
            const Eigen::Isometry2d &T = node.pose;
            include(T.translation().x(), T.translation().y());
            for (const auto &p : node.scan_points)
            {
                const Eigen::Vector2d pw = T * p;
                include(pw.x(), pw.y());
            }
        }

        // Margin so rays that hit the edge of the bounds stay in the grid.
        const double margin = 2.0 * resolution_;
        min_x -= margin;
        min_y -= margin;
        max_x += margin;
        max_y += margin;

        map_output.origin_x = min_x;
        map_output.origin_y = min_y;
        map_output.width = static_cast<uint32_t>(std::ceil((max_x - min_x) / resolution_)) + 1;
        map_output.height = static_cast<uint32_t>(std::ceil((max_y - min_y) / resolution_)) + 1;

        const size_t n_cells = static_cast<size_t>(map_output.width) * map_output.height;
        
        // single array of log-odds values for the entire map initialized to 0
        std::vector<float> log_odds(n_cells, 0.0f);

        // ray cast every stored scan
        for (const auto &node : nodes)
        {
            const Eigen::Isometry2d &T = node.pose;
            const double rx = T.translation().x();
            const double ry = T.translation().y();

            int robot_cx = 0, robot_cy = 0;
            if (!worldToCell(rx, ry, resolution_, map_output.origin_x, map_output.origin_y, map_output.width, map_output.height, robot_cx, robot_cy))
            {
                continue;
            }

            for (const auto &p : node.scan_points)
            {
                const Eigen::Vector2d pw = T * p;

                int hit_cx = 0, hit_cy = 0;
                if (!worldToCell(pw.x(), pw.y(), resolution_, map_output.origin_x, map_output.origin_y, map_output.width, map_output.height, hit_cx, hit_cy))
                {
                    continue;
                }
                if (robot_cx == hit_cx && robot_cy == hit_cy)
                {
                    continue; // point at the sensor
                }

                auto idx = [&](int cx, int cy)
                {
                    return static_cast<size_t>(cy) * map_output.width + static_cast<size_t>(cx);
                };

                // Cells along the ray (robot -> hit, exclusive of the endpoint)
                // are free space.
                bresenham(robot_cx, robot_cy, hit_cx, hit_cy,
                          [&](int cx, int cy)
                          {
                              float &v = log_odds[idx(cx, cy)];
                              v = std::clamp(v + kLogFree, -kLogClamp, kLogClamp);
                          });

                // Update for the hit cell, previously set free, now has to be occupied.
                float &v = log_odds[idx(hit_cx, hit_cy)];
                v = std::clamp(v - kLogFree + kLogOccupied, -kLogClamp, kLogClamp);
            }
        }

        // Convert log-odds back to OccupancyGrid data
        map_output.data.resize(n_cells);
        for (size_t i = 0; i < n_cells; ++i)
        {
            const float l = log_odds[i];
            if (l == 0.0f)
            {
                map_output.data[i] = -1; // never observed
            }
            else
            {
                const float p = 1.0f / (1.0f + std::exp(-l));
                map_output.data[i] = static_cast<int8_t>(std::lround(p * 100.0f));
            }
        }

        return map_output;
    }

} // namespace graph_slam
