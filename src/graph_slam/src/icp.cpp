#include <iostream>
#include <algorithm>
#include <iterator>
#include <numeric>

#include "graph_slam/icp.hpp"

/*
TODO abstract ICP class with abstracted CorrespondenceFinder and Loss classes
TODO plane 2 plane ICP
TODO outlier removal
TODO robust kernel weighting
*/

using namespace graph_slam::icp;

ICP::ICP(const std::shared_ptr<std::vector<Eigen::Vector2d>> scan, const int max_iterations, const double error_threshold):
    max_iterations{max_iterations}, reference_scan{*scan}, current_scan{*scan}, _error_threshold{error_threshold} {};

ICP::ICP() {};

void ICP::remove_outliers() {
    // TODO implement outlier removal
};

void ICP::determine_correspondences() {

    const size_t num_pts = this->current_scan.size();

    // clear and reserve a vector the size of current scan    
    correspondences.clear();
    correspondences.reserve(num_pts);

    for (size_t query = 0; query < num_pts; query++)
    {
        const Eigen::Vector2d point = this->current_scan[query];
        int idx = 0;
        double min_dist_sq = (point - this->reference_scan[0]).squaredNorm();

        // check through all points in the reference scan
        for (size_t match = 1; match < this->reference_scan.size(); match++)
        {
            // squared norm is enough to indicate magnitude of distance without sqrt operation
            // small gainz are actually big gainz
            const double dist_sq = (point - reference_scan[match]).squaredNorm();

            // update min dist if better found
            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                idx = static_cast<int>(match);
            }
        }
        correspondences.emplace_back(idx);
    }
};

ICPResult ICP::estimate_transform() {
    // Centroids

    const Eigen::Vector2d y_centroid = compute_centroid(this->reference_scan);
    const Eigen::Vector2d x_centroid = compute_centroid(this->current_scan);

    // Covariance
    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    for (size_t i = 0; i < this->current_scan.size(); ++i) {
        const Eigen::Vector2d x = this->current_scan[i] - x_centroid;
        const Eigen::Vector2d y = this->reference_scan[correspondences[i]] - y_centroid;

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
    const Eigen::Vector2d t = y_centroid - R * x_centroid;

    // Error update
    double error = 0.0;

    for (size_t i = 0; i < this->current_scan.size(); ++i) {
        Eigen::Vector2d transformed = R * this->current_scan[i] + t;
        error += (transformed - this->reference_scan[correspondences[i]]).squaredNorm();
    }
    error = std::sqrt(error / this->current_scan.size());

    const ICPResult incremental{R, t, error, this->_result.iterations + 1};
    return incremental;
};

Eigen::Vector2d ICP::compute_centroid(const std::vector<Eigen::Vector2d>& scan) {
    const size_t size = scan.size();

    const Eigen::Vector2d sum = std::reduce(scan.cbegin(), scan.cend(), Eigen::Vector2d{0., 0.});

    const Eigen::Vector2d centroid = sum / size;
    
    return centroid;
}

void ICP::transform_scan(const ICPResult& result) {
    const Eigen::Matrix2d R = result.R;
    const Eigen::Vector2d t = result.t;

    std::transform(this->current_scan.begin(), this->current_scan.end(), this->current_scan.begin(),
        [&R, &t](const Eigen::Vector2d& point){
            return R * point + t;
        }
    );
};

void ICP::update_result(const ICPResult& result) {
    // Incremental update of Rotation
    this->_result.R = result.R * this->_result.R;
    // Incremental update of Translation
    this->_result.t = result.R * this->_result.t + result.t;
    // Update error
    this->_result.error = result.error;
    // increment iterations
    this->_result.iterations++;
}

void ICP::update_scans(const std::vector<Eigen::Vector2d>& scan) {
    // update reference
    this->reference_scan = current_scan;
    // update query
    this->current_scan = scan;
}

ICPResult ICP::register_scan(const std::vector<Eigen::Vector2d>& scan) {
    // update reference and query
    update_scans(scan);

    // runs until convergence criterion (error threshold or max iterations) met
    while (true)
    {
        // determine correspondences
        determine_correspondences();

        // compute transformation params
        const ICPResult iterative_result = estimate_transform();

        update_result(iterative_result);

        // transform scan
        transform_scan(iterative_result);
        // break loop if still not converged
        if (iterative_result.iterations == this->max_iterations) {
            break;
        }
        // 
        if (iterative_result.error <= this->_error_threshold) {
            break;
        }
        
    }    
    return this->_result;
};

void ICP::set_reference_scan(const std::vector<Eigen::Vector2d>& scan) {
    this->reference_scan = scan;
}