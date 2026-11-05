#pragma once
#include "Eigen/Dense"

namespace graph_slam::kernel
{
    /**
     * Kernel for weighting errors; default: `step`
    **/
    class Kernel {
        protected:
            double _kernel_param = 100.0;       // parameter for optimisation (different connotations in different methods)
            
        public:
            /**
             * Updates kernel threshold for weighting
             * @param new_param value to be assigned to the kernel param; default: `100.0`
            **/
            void set_param(const double new_param);

            /**
             * Weights error based on tolerance to reject outliers
             * @param error expected - actual
             * @returns `e` * `w`, if `e` < `tol`, else `0`
            **/
            virtual double weight(const double error);

            /**
             * Virtual Destructor
            **/
            virtual ~Kernel() = default;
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

    /**
     * Weights error based on the Geman-McClure function.
    **/
    class Geman_McClure : public Kernel {
        /**
         * Weights error based on the Geman-McClure function.
         * @param error expected - actual
         * @returns `((e ^ 2) / 2) / (1 + e ^ 2)`
        **/
        double weight(const double error) override;
    };

    /**
     * Weights error based on the Welsch function.
    **/
    class Welsch : public Kernel {
        /**
         * Weights error based on the Welsch function.
         * @param error expected - actual
         * @returns `c^2 / 2 * [1 - e^(-(x/c)^2)]`
        **/
        double weight(const double error) override;
    };

    /**
     * Weights error based on the Cauchy function.
    **/
    class Cauchy : public Kernel {
        /**
         * Weights error based on the Cauchy function.
         * @param error expected - actual
         * @returns `c^2 / 2 * log(1+(x/c)^2)`
        **/
        double weight(const double error) override;
    };
}