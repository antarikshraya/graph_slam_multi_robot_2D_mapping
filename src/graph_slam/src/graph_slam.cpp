#include "graph_slam/graph_slam.hpp"

using namespace graph_slam;

uint32_t PoseGraph::addNode(const Eigen::Isometry3d &pose, std::vector<Eigen::Vector2d> scan)
{
    nodes_.push_back({pose, scan});
    return static_cast<uint32_t>(nodes_.size() - 1);
}

void PoseGraph::addEdge(uint32_t from, uint32_t to, const Eigen::Isometry3d &relative_transform,
                        const Eigen::Matrix<double, 6, 6> &information, PoseEdge::Type type)
{
    edges_.push_back({from, to, relative_transform, information, type});
}

PoseNode &PoseGraph::node(uint32_t i) { return nodes_[i]; }
const PoseNode &PoseGraph::node(uint32_t i) const { return nodes_[i]; }

std::vector<PoseNode> &PoseGraph::nodes() { return nodes_; }
const std::vector<PoseNode> &PoseGraph::nodes() const { return nodes_; }

std::vector<PoseEdge> &PoseGraph::edges() { return edges_; }
const std::vector<PoseEdge> &PoseGraph::edges() const { return edges_; }

uint32_t PoseGraph::numNodes() const { return static_cast<uint32_t>(nodes_.size()); }
uint32_t PoseGraph::numEdges() const { return static_cast<uint32_t>(edges_.size()); }

uint32_t PoseGraph::latestNodeIndex() const { return numNodes() - 1; }