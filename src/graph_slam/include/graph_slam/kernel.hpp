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
             * @param error expected - actual
             * @returns `e` * `w`, if `e` < `tol`, else `0`
            **/
            virtual double weight(const double error);
        };

    /**
     * Weights error based on the Huber function.
    **/
    class Huber : public Kernel {
        /**
         * Weights error based on the Huber function.
         * @param error expected - actual
         * @returns `e^2 / 2` if `e` < `tol`, else `d * (|e| - d/2)`
        **/
        double weight(const double error) override;
    };

    /**
     * Smooth approximation of the Huber function.
    **/
    class Pseudo_Huber : public Kernel {
        /**
         * Smooth approximation of the Huber function.
         * @param error expected - actual
         * @returns `d^2 * (sqrt(1 + (e/d)^2) - 1)`
        **/
        double weight(const double error) override;
    };

    class Geman_McClure : public Kernel {
        double weight(const double error) override;
    };

    class Welsch : public Kernel {
        double weight(const double error) override;
    };
}