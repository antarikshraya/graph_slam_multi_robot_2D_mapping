#include "graph_slam/kernel.hpp"

using namespace graph_slam::kernel;

void Kernel::set_threshold(const double tolerance) {
    _kernel_tolerance = tolerance;
}

double Kernel::weight(const double error) {
    // simple kernel -> reject outliers
    if (error < _kernel_tolerance) {
        return _error_weight;
    }
    return 0.0;
};