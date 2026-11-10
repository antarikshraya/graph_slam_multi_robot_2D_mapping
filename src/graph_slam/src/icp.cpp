#include <iostream>
#include <algorithm>
#include <iterator>
#include <numeric>
#include <string>

#include "graph_slam/icp.hpp"

using namespace graph_slam::icp;

ICP::ICP(ICP_Mode& mode, const int max_iters, const double error_threshold):
    _icp_mode{mode}, _max_iterations{max_iters}, _error_threshold{error_threshold} {};

ICPResult Pt2Pt::estimate_transform() {
    Eigen::Vector2d matched_ref_centroid = Eigen::Vector2d::Zero();
    Eigen::Vector2d curr_centroid = Eigen::Vector2d::Zero();


    for (size_t i = 0; i < _num_curr_pts; ++i) {
        // Compute centroids of matched reference and current scans
        matched_ref_centroid += _reference_scan[_correspondences[i]];
        curr_centroid += _current_scan[i];
    }
    matched_ref_centroid /= static_cast<double>(_num_curr_pts);
    curr_centroid /= static_cast<double>(_num_curr_pts);

    // Covariance
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    for (size_t i = 0; i < _num_curr_pts; ++i) {
        const Eigen::Vector2d x = _current_scan[i] - curr_centroid;
        const Eigen::Vector2d y = _reference_scan[_correspondences[i]] - matched_ref_centroid;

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
    const Eigen::Vector2d t = matched_ref_centroid - R * curr_centroid;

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

void ICP_Mode::prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan, const Eigen::Isometry2d& initial_guess) {
    // Eigen::Matrix2d R_inv = _result.R.inverse();
    // Eigen::Vector2d t = _result.t;
    // for(size_t i=0; i<_last_raw_scan.size(); i++) {
    //     _reference_scan[i] =  R_inv * (_last_raw_scan[i] - t);
    // }
    _reference_scan = _last_raw_scan;

    _current_scan = scan;

    // Odometry based transformation on current scan
    const Eigen::Matrix2d rotation = initial_guess.linear();
    const Eigen::Vector2d translation = initial_guess.translation();
    // _reference_scan.clear();
    // _reference_scan.reserve(_last_raw_scan.size());
    for (Eigen::Vector2d& point : _current_scan) {
        point = rotation * point + translation;
    }
    // New raw query scan.
    // Remember the raw scan for the next registration.
    _last_raw_scan = scan;
    // update scan size
    _num_curr_pts = _current_scan.size();

    // Reset the accumulated result so each registration starts from identity.
    _result = ICPResult{};
}

void Pt2Plane::prepare_for_next_scan(const std::vector<Eigen::Vector2d>& scan, const Eigen::Isometry2d& initial_guess) {
    ICP_Mode::prepare_for_next_scan(scan, initial_guess);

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

ICPResult ICP::register_scan(const std::vector<Eigen::Vector2d>& scan, const Eigen::Isometry2d& initial_guess) {
    // update reference and query
    _icp_mode.prepare_for_next_scan(scan, initial_guess);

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
    const Eigen::Vector3d dx = H.bdcSvd(Eigen::ComputeFullU | Eigen::ComputeFullV).solve(-g);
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

        const Eigen::Vector2d e = point - query;

        // instantaneous J
        const Eigen::MatrixXd J = Jacobian(point);
        const Eigen::MatrixXd Jt = J.transpose();

        // weighting factor
        const double w = _kernel.weight(e.norm());

        // update hessian
        H += w * Jt * J;
        // update gradient
        g += w * Jt * e;
    }

    // H * dx = -g -> dx = H^-1 * -g
    const Eigen::Vector3d dx = H.bdcSvd(Eigen::ComputeFullU | Eigen::ComputeFullV).solve(-g);
    Eigen::Vector3d normalized_dx = dx;
    normalized_dx(2) = atan2(sin(normalized_dx(2)), cos(normalized_dx(2)));
    const Eigen::Matrix2d delta_R = R_mat(normalized_dx(2));
    const Eigen::Vector2d delta_t = normalized_dx.head<2>();

    for (size_t i = 0; i < _num_curr_pts; ++i)
    {
        const Eigen::Vector2d corrected = delta_R * _current_scan[i] + delta_t;
        const Eigen::Vector2d residual = corrected - _reference_scan[_correspondences[i]];
        chi += residual.squaredNorm();
    }

    const double rms_error = std::sqrt(chi / _num_curr_pts);
    const ICPResult incremental{delta_R, delta_t, rms_error, _result.iterations + 1};
    return incremental;
}

void ICP_Mode::determine_correspondences() {
    // clear and reserve a vector the size of current scan    
    _correspondences.clear();
    _correspondences.reserve(_num_curr_pts);

    const double MAX_DIST_THRESH = 800.0; // [m]

    for (size_t query = 0; query < _num_curr_pts; query++)
    {
        const Eigen::Vector2d point = _current_scan[query];
        int idx = 0;
        double min_dist_sq = (point - _reference_scan[0]).squaredNorm();

        double dist_sq = 0.0;

        // check through all points in the reference scan
        for (size_t match = 1; match < _reference_scan.size(); match++)
        {
            // squared norm is enough to indicate magnitude of distance without sqrt operation
            // small gainz are actually big gainz
            dist_sq = (point - _reference_scan[match]).squaredNorm();

            // update min dist if better found
            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                idx = static_cast<int>(match);
            }
        }
        if (dist_sq < MAX_DIST_THRESH) {
            _correspondences.emplace_back(idx);
        }
        // _correspondences.emplace_back(idx);
    }
};