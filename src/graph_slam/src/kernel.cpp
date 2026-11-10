#include "graph_slam/kernel.hpp"
#include <cmath>
#include <stdexcept>

using namespace graph_slam::kernel;

void Kernel::set_param(const double new_param) {
    if (!std::isfinite(new_param) || new_param <= 0.0) {
        throw std::invalid_argument("Kernel scale must be finite and greater than zero");
    }
    _kernel_param = new_param;
}

double Kernel::weight(const double error) {
    if (std::isfinite(error) && std::abs(error) <= _kernel_param) {
        return 1.0;
    }
    return 0.0;
};

std::unique_ptr<Kernel> Kernel::clone() const {
    return std::make_unique<Kernel>(*this);
}

double Huber::weight(const double error) {
    const double residual = std::abs(error);
    if (!std::isfinite(residual)) {
        return 0.0;
    }
    return residual <= _kernel_param ? 1.0 : _kernel_param / residual;
}

std::unique_ptr<Kernel> Huber::clone() const {
    return std::make_unique<Huber>(*this);
}

double Pseudo_Huber::weight(const double error) {
    if (!std::isfinite(error)) {
        return 0.0;
    }
    const double normalized = error / _kernel_param;
    return 1.0 / std::sqrt(1.0 + normalized * normalized);
}

std::unique_ptr<Kernel> Pseudo_Huber::clone() const {
    return std::make_unique<Pseudo_Huber>(*this);
}

double Geman_McClure::weight(const double error) {
    if (!std::isfinite(error)) {
        return 0.0;
    }
    const double normalized = error / _kernel_param;
    const double denominator = 1.0 + normalized * normalized;
    return 1.0 / (denominator * denominator);
}

std::unique_ptr<Kernel> Geman_McClure::clone() const {
    return std::make_unique<Geman_McClure>(*this);
}

double Welsch::weight(const double error) {
    if (!std::isfinite(error)) {
        return 0.0;
    }
    const double normalized = error / _kernel_param;
    return std::exp(-normalized * normalized);
}

std::unique_ptr<Kernel> Welsch::clone() const {
    return std::make_unique<Welsch>(*this);
}

double Cauchy::weight(const double error) {
    if (!std::isfinite(error)) {
        return 0.0;
    }
    const double normalized = error / _kernel_param;
    return 1.0 / (1.0 + normalized * normalized);
}

std::unique_ptr<Kernel> Cauchy::clone() const {
    return std::make_unique<Cauchy>(*this);
}