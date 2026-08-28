#include <iostream>
#include <algorithm>
#include <iterator>
#include <numeric>
#include <string>

#include "graph_slam/icp.hpp"

/*
TODO plane 2 plane ICP
*/

using namespace graph_slam::icp;

ICP::ICP(ICP_Mode& mode, const int max_iters, const double error_threshold):
    _icp_mode{mode}, _max_iterations{max_iters}, _error_threshold{error_threshold} {};

ICPResult Pt2Pt::estimate_transform() {
    // Centroids

    const Eigen::Vector2d ref_centroid = compute_centroid(_reference_scan);
    const Eigen::Vector2d curr_centroid = compute_centroid(_current_scan);

    // Covariance
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    for (size_t i = 0; i < _num_curr_pts; ++i) {
        const Eigen::Vector2d x = _current_scan[i] - curr_centroid;
        const Eigen::Vector2d y = _reference_scan[_correspondences[i]] - ref_centroid;

        H += x * y.transpose();
    }

    // SVD(H) = U * D * V.t
    const Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Matrix2d U = svd.matrixU();
    const Eigen::Matrix2d V = svd.matrixV();

    // reflection correction
    Eigen::Matrix2d D = Eigen::Matrix2d::Identity();

    // was getting det -1, so this is just here to fix the final R
    if ((V * U.transpose()).determinant() < 0.0)
    {
        D(1, 1) = -1.0;
    }

    // Rotation: V * U.t
    const Eigen::Matrix2d R = V * D * U.transpose();

    // Translation: y0 - R * x0
    const Eigen::Vector2d t = ref_centroid - R * curr_centroid;

    // Error update
    double error = 0.0;

    for (size_t i = 0; i < _num_curr_pts; ++i) {
        Eigen::Vector2d transformed = R * _current_scan[i] + t;
        error += (transformed - _reference_scan[_correspondences[i]]).squaredNorm();
    }
    error = std::sqrt(error / _num_curr_pts);

    const ICPResult incremental{R, t, error, _result.iterations + 1};
    return incremental;
};

Eigen::Vector2d ICP_Mode::compute_centroid(const std::vector<Eigen::Vector2d>& scan) {

    // sum all points
    const Eigen::Vector2d sum = std::reduce(scan.cbegin(), scan.cend(), Eigen::Vector2d{0., 0.});
    // normalise
    const Eigen::Vector2d centroid = sum / scan.size();
    
    return centroid;
}

void ICP_Mode::transform_scan(const ICPResult& result) {
    const Eigen::Matrix2d R = result.R;
    const Eigen::Vector2d t = result.t;

    std::transform(_current_scan.begin(), _current_scan.end(), _current_scan.begin(),
        [&R, &t](const Eigen::Vector2d& point){
            return R * point + t;
        }
    );
};

void ICP_Mode::update_result(const ICPResult& result) {
    // Incremental update of Rotation
    _result.R = result.R * _result.R;
    // Incremental update of Translation
    _result.t = result.R * _result.t + result.t;
    // Update error
    _result.error = result.error;
    // increment iterations
    _result.iterations++;
}

void ICP_Mode::prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan) {
    // Reference is the previous RAW scan, not the ICP-transformed one.
    _reference_scan = _last_raw_scan;
    // New raw query scan.
    _current_scan = scan;
    // Remember the raw scan for the next registration.
    _last_raw_scan = scan;
    // update scan size
    _num_curr_pts = _current_scan.size();

    // Reset the accumulated result so each registration starts from identity.
    _result = ICPResult{};
}

void Pt2Plane::prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan) {
    ICP_Mode::prepare_for_next_scan(scan);

    // reset flags
    _normals_computed = false;
    // reset params
    _params = Eigen::Vector3d::Zero();
}

ICPResult ICP_Mode::result() const {
    return _result;
}

void ICP::set_verbose(bool flag) {
    _verbose = flag;
};

ICPResult ICP::register_scan(const std::vector<Eigen::Vector2d>& scan) {
    // update reference and query
    _icp_mode.prepare_for_next_scan(scan);

    // std::cout<<"Scan updated"<<std::endl;
    // runs until convergence criterion (error threshold or max iterations) met
    while (true)
    {
        // determine correspondences
        _icp_mode.determine_correspondences();

        // compute transformation params
        ICPResult iterative_result = _icp_mode.estimate_transform();

        _icp_mode.update_result(iterative_result);

        // transform scan
        _icp_mode.transform_scan(iterative_result);

        // log iterative result
        if (_verbose) {
            std::string tpid = typeid(_icp_mode).name();
            std::string mode_name;
            if (tpid.find("Plane") != std::string::npos) {
                mode_name = "pt2plane";
            }
            else if (tpid.find("LS") != std::string::npos) {
                mode_name = "pt2pt_ls";
            }
            else {
                mode_name = "pt2pt";
            }
            std::cout << mode_name << ";" << iterative_result.iterations << ";" << iterative_result.error << ";\n";
        }

        // std::cout << "\niter: " << iterative_result.iterations <<
        // "\nR: " << iterative_result.R << "\nt:" << iterative_result.t;

        // break loop if either criterion met
        if (check_iteration(iterative_result) || check_error_threshold(iterative_result)) {
            break;
        }        
    }    
    return _icp_mode.result();
};

void ICP::set_reference_scan(const std::vector<Eigen::Vector2d>& scan) {
    _icp_mode.set_reference_scan(scan);
}

void ICP_Mode::set_reference_scan(const std::vector<Eigen::Vector2d>& scan) {
    _reference_scan = scan;
    _current_scan = scan;
    _last_raw_scan = scan;
    _num_curr_pts = _current_scan.size();
}

bool ICP::check_iteration(const ICPResult& iterative) const {
    return iterative.iterations >= _max_iterations;
}

bool ICP::check_error_threshold(const ICPResult& iterative) const {
    return iterative.error <= _error_threshold;
}

void Pt2Plane::compute_normals() {
    // reserve space in normals
    _normals.reserve(_reference_scan.size());

    double dy = 0;  // y derivative
    double dx = 0;  // x derivative

    // for terminal indices: forward/ backward difference
    // for non-terminal indices: central difference
    // 2d normal = -dy/dx

    // i_1 - i_0
    dy = _reference_scan[1].y() - _reference_scan[0].y();
    dx = _reference_scan[1].x() - _reference_scan[0].x();

    // first normal
    _normals[0] = Eigen::Vector2d{-dy, dx}.normalized();

    const size_t num_ref_pts = _reference_scan.size();

    // i_n - i_n-1
    dy = _reference_scan[num_ref_pts -1].y() - _reference_scan[num_ref_pts -2].y();
    dx = _reference_scan[num_ref_pts -1].x() - _reference_scan[num_ref_pts -2].x();

    // last normal
    _normals[num_ref_pts - 1] = Eigen::Vector2d{-dy, dx}.normalized();

    // compute normals for each index in reference (except terminal)
    for (size_t i = 1; i < num_ref_pts - 1; i++)
    {
        const Eigen::Vector2d prev = _reference_scan[i - 1];
        const Eigen::Vector2d next = _reference_scan[i + 1];
        const Eigen::Vector2d curr = _reference_scan[i];

        dy = prev.y() - next.y();
        dx = prev.x() - next.x();

        _normals[i] = Eigen::Vector2d{-dy, dx}.normalized();
    }
    
    // switch flag on
    _normals_computed = true;
}

void Pt2Plane::determine_correspondences() {
    ICP_Mode::determine_correspondences();

    // additionally, compute normals
    if (!_normals_computed) {
        compute_normals();
    }
};

ICPResult Pt2Plane::estimate_transform() {

    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();   // Hessian Matrix
    Eigen::Vector3d g = Eigen::Vector3d::Zero();   // gradient vector
    double chi = 0.0;                              // error_squared

    // Main Gauss Newton step

    for (size_t i = 0; i < _num_curr_pts; i++)
    {
        const Eigen::Vector2d point = _current_scan[i];
        const Eigen::Vector2d query = _reference_scan[_correspondences[i]];
        // normal at correspondence
        const Eigen::Vector2d normal = _normals[_correspondences[i]];

        // error update using normal projection
        double e = normal.dot(_R * point + _t - query);

        // instantaneous J
        const Eigen::MatrixXd J = normal.transpose() * Jacobian(point);
        const Eigen::MatrixXd Jt = J.transpose();

        // weighting factor
        const double w = _kernel.weight(e);

        // update hessian
        H += w * Jt * J;
        // update gradient
        g += w * Jt * e;
        // update chi
        chi += e * e;
    }

    // H * dx = -g -> dx = H^-1 * -g
    const Eigen::Vector3d dx = H.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(-g);
    // increment estimate
    _params += dx;

    // normalise angle
    _params(2) = atan2(sin(_params(2)), cos(_params(2)));

    // update R incrementally
    _R = R_mat(_params(2));
    // update t incrementally
    _t = {_params(0), _params(1)};

    // rms error
    chi = std::sqrt(chi / _num_curr_pts);
    
    const ICPResult incremental{_R, _t, chi, _result.iterations + 1};
    return incremental;
};

Eigen::Matrix2d ICP_Mode::dR_mat(const double angle) {
    Eigen::Matrix2d dr;
    dr << -sin(angle), -cos(angle), cos(angle), -sin(angle);
    return dr;
}

Eigen::Matrix2d ICP_Mode::R_mat(const double angle) {
    Eigen::Matrix2d R;
    R << cos(angle), -sin(angle), sin(angle), cos(angle);
    return R;
}

Eigen::MatrixXd ICP_Mode::Jacobian(const Eigen::Vector2d& point) {
    // rotation derivative
    const Eigen::Matrix2d dR = dR_mat(0);
    const Eigen::Vector2d R_pi = dR * point;
    // 2x3 Jacobian
    Eigen::MatrixXd J(2, 3);
    J << 1, 0, R_pi.x(), 0, 1, R_pi.y();
    return J;
}

void Pt2Pt_LS::prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan) {
    ICP_Mode::prepare_for_next_scan(scan);
    // reset params
    _params = Eigen::Vector3d::Zero();
}

void ICP_Mode::set_kernel(graph_slam::kernel::Kernel& kernel) {
    _kernel = kernel;
}

ICPResult Pt2Pt_LS::estimate_transform() {

    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();   // Hessian Matrix
    Eigen::Vector3d g = Eigen::Vector3d::Zero();   // gradient vector
    double chi = 0.0;                              // error_squared

    // Main Gauss Newton step

    for (size_t i = 0; i < _num_curr_pts; i++)
    {
        const Eigen::Vector2d point = _current_scan[i];
        const Eigen::Vector2d query = _reference_scan[_correspondences[i]];

        // error update
        Eigen::Vector2d e = _R * point + _t - query;

        // instantaneous J
        const Eigen::MatrixXd J = Jacobian(point);
        const Eigen::MatrixXd Jt = J.transpose();

        // weighting factor
        const double w = _kernel.weight(e.norm());

        // update hessian
        H += w * Jt * J;
        // update gradient
        g += w * Jt * e;
        // update chi
        chi += e.transpose() * e;
    }

    // H * dx = -g -> dx = H^-1 * -g
    const Eigen::Vector3d dx = H.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(-g);
    // increment estimate
    _params += dx;

    // normalise angle
    _params(2) = atan2(sin(_params(2)), cos(_params(2)));

    // update R incrementally
    _R = R_mat(_params(2));
    // update t incrementally
    _t = {_params(0), _params(1)};

    // rms error
    chi = std::sqrt(chi / _num_curr_pts);
    
    const ICPResult incremental{_R, _t, chi, _result.iterations + 1};
    return incremental;
}

void ICP_Mode::determine_correspondences() {
    // clear and reserve a vector the size of current scan    
    _correspondences.clear();
    _correspondences.reserve(_num_curr_pts);

    for (size_t query = 0; query < _num_curr_pts; query++)
    {
        const Eigen::Vector2d point = _current_scan[query];
        int idx = 0;
        double min_dist_sq = (point - _reference_scan[0]).squaredNorm();

        // check through all points in the reference scan
        for (size_t match = 1; match < _reference_scan.size(); match++)
        {
            // squared norm is enough to indicate magnitude of distance without sqrt operation
            // small gainz are actually big gainz
            const double dist_sq = (point - _reference_scan[match]).squaredNorm();

            // update min dist if better found
            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                idx = static_cast<int>(match);
            }
        }
        _correspondences.emplace_back(idx);
    }
};