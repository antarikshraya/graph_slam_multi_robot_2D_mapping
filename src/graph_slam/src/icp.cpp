#include <iostream>
#include <algorithm>
#include <iterator>
#include <numeric>

#include "graph_slam/icp.hpp"

/*
TODO plane 2 plane ICP
TODO robust kernel weighting
*/

using namespace graph_slam::icp;

ICP::ICP(ICP_Mode& mode, const int max_iters, const double error_threshold):
    _icp_mode{mode}, _max_iterations{max_iters}, _error_threshold{error_threshold} {};

void Pt2Pt::determine_correspondences() {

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

void ICP_Mode::update_scans(const std::vector<Eigen::Vector2d>& scan) {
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

ICPResult ICP_Mode::result() const {
    return _result;
}

ICPResult ICP::register_scan(const std::vector<Eigen::Vector2d>& scan) {
    // update reference and query
    _icp_mode.update_scans(scan);
    // catches iterative result
    ICPResult iterative_result;

    std::cout<<"Scan updated"<<std::endl;
    // runs until convergence criterion (error threshold or max iterations) met
    while (true)
    {
        // determine correspondences
        _icp_mode.determine_correspondences();

        // compute transformation params
        iterative_result = _icp_mode.estimate_transform();

        _icp_mode.update_result(iterative_result);

        // transform scan
        _icp_mode.transform_scan(iterative_result);

        std::cout << "\niter: " << iterative_result.iterations <<
        "\nR: " << iterative_result.R << "\nt:" << iterative_result.t;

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