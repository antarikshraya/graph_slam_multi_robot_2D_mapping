#include "graph_slam/kernel.hpp"
#include <iostream>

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

double Huber::weight(const double error) {
    // simple kernel -> reject outliers
    if (error <= _kernel_tolerance) {
        // e^2 / 2
        return 0.5 * error * error;
    }
    // d * (|e| - d/2)
    return _kernel_tolerance * (abs(error) - _kernel_tolerance / 2);
};

double Pseudo_Huber::weight(const double error) {
    // d^2 * (sqrt(1 + (e/d)^2) - 1)
    return std::pow(_kernel_tolerance, 2) * (std::sqrt(1 + std::pow(error/_kernel_tolerance, 2)) - 1);
}