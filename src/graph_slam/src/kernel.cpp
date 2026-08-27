#include "graph_slam/kernel.hpp"
#include <iostream>

using namespace graph_slam::kernel;

void Kernel::set_param(const double new_param) {
    _kernel_param = new_param;
}

double Kernel::weight(const double error) {
    // simple kernel -> reject outliers
    if (error < _kernel_param) {
        return _error_weight;
    }
    return 0.0;
};

double Huber::weight(const double error) {
    // simple kernel -> reject outliers
    if (error <= _kernel_param) {
        // e^2 / 2
        return 0.5 * error * error;
    }
    // d * (|e| - d/2)
    return _kernel_param * (abs(error) - _kernel_param / 2);
};

double Pseudo_Huber::weight(const double error) {
    // d^2 * (sqrt(1 + (e/d)^2) - 1)
    return std::pow(_kernel_param, 2) * (std::sqrt(1 + std::pow(error/_kernel_param, 2)) - 1);
}

double Geman_McClure::weight(const double error) {
    // e ^ 2
    const double error_sq = std::pow(error, 2);
    // `((e ^ 2) / 2) / (1 + e ^ 2)`
    return (error_sq / 2) / (1 + error_sq);
}

double Welsch::weight(const double error) {
    // c^2 / 2 * [1 - e^(-(x/c)^2)]
    return 0.5 * std::pow(_kernel_param, 2) * (1 - std::exp(-std::pow(error / _kernel_param, 2)));
}

double Cauchy::weight(const double error) {
    // c^2 / 2 * log(1+(x/c)^2)
    return 0.5 * std::pow(_kernel_param, 2) * std::log(1 + std::pow(error / _kernel_param, 2));
}