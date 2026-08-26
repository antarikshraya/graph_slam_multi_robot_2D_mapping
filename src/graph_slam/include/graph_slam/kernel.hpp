#pragma once
#include "Eigen/Dense"

namespace graph_slam::kernel
{
    /**
     * Kernel for weighting errors; default: `simple`
    **/
    class Kernel {
        protected:
            double _kernel_tolerance = 100.0;   // tolerance for error weighting (currently used in: `Pt2Pt_LS`)
            
            double _error_weight = 1.0;         // weighting applied to error; default: `1.0`

        public:
            /**
             * Updates kernel threshold for weighting
             * @param tolerance value beyond which error is truncated; default: `100.0`
            **/
            void set_threshold(const double tolerance);

            /**
             * Weights error based on tolerance to reject outliers
             * @param error vector
             * @returns `e` * `w`, if `e` < `tol`, else `0`
            **/
            virtual double weight(const double error);
        };

    /**
     * Weights error based on the Huber function.
    **/
    class Huber : public Kernel{
        double weight(const double error) override;
    };   
}