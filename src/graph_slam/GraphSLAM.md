# Graph SLAM

## Prerequisites
- Bayes Filter
$$\mathrm{bel}(x_t) = \eta \, p(z_t \mid x_t)\int p(x_t \mid x_{t-1}, u_t)\,\mathrm{bel}(x_{t-1})\,dx_{t-1}$$

- Propagating uncertainty through nonlinear transformations
- Whitening residuals with information matrices
- Gauge freedoms and observability

## Basic Theory
**Factor Graph:**
A factor graph is a bipartitie graph, the variable nodes hold unknown states and factor edges holding the probabilistic constraints.



## External Libraries
**CSparse:** A library to solve sparse Cholesky Factorization. We would need to solve $$H\Delta x^{*} = -b$$