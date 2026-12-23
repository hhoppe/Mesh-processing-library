// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_NONLINEAROPTIMIZATION_H_
#define MESH_PROCESSING_LIBHH_NONLINEAROPTIMIZATION_H_

#include <functional>  // std::function
#include <optional>

#include "libHh/Array.h"
#include "libHh/ConsoleProgress.h"
#include "libHh/MathOp.h"  // my_mod()
#include "libHh/Matrix.h"
#include "libHh/Parallel.h"

namespace hh {

// Nonlinear optimization: find the n-dimensional vector x that minimizes a function f(x) : R^n -> R.
// Given:
//  - a container vector x,
//  - a function eval that evaluates both f(x) and \grad f(x) == (df / dx_1, df / dx_2, ..., df / dx_n);
//     its signature is: double eval(ArrayView<double> ret_grad), where the return value is f(x).
// The member function solve() iteratively calls eval to minimize f, starting from some initial guess x_0
//  provided in x, and places the obtained minimum in x.  It returns false if the solution fails to converge.
// The optimization iterates until machine-precision convergence, or until a maximum number of evaluations
//  provided using set_max_neval().
// Eval = double (&)(ArrayView<double>)
template <typename Eval> class NonlinearOptimization : noncopyable {
 public:
  explicit NonlinearOptimization(ArrayView<double> x, Eval eval = Eval()) : NonlinearOptimization(nullptr, x, eval) {
    _debug = getenv_int("NLOPT_DEBUG");
  }
  void set_max_neval(int max_neval) { _max_neval = max_neval; }  // Default is -1, which signifies infinity.
  // Also stop when the function value decreases by less than the fraction tol of its magnitude over the last window
  //  iterations (successful line searches), i.e. when f_{k-window} - f_k < tol * |f_k|.  This criterion suits
  //  functions whose minimum is far from zero, and it is disabled by the default tol == 0.
  void set_min_relative_decrease(double tol, int window) {
    assertx(tol >= 0. && window > 0);
    _min_relative_decrease = tol;
    _relative_decrease_window = window;
  }
  // Set a function called after each successful line search, when _x holds the new iterate; the most recent call
  //  to eval was at that _x.  It is not called for the trial points rejected by the line search.
  void set_iteration_callback(std::function<void()> callback) { _iteration_callback = std::move(callback); }
  // Show the progress on the console, as a fraction of the maximum number of evaluations, or, for the stopping
  //  criterion of set_min_relative_decrease(), as an estimate of how close the relative decrease is to tol.
  void set_progress(string task_name) { _progress.emplace(std::move(task_name)); }
  [[nodiscard]] bool solve() {  // Returns success.
    const bool success = solve_i();
    if (_progress) _progress->clear();
    return success;
  }

 private:
  // ** Approach-independent:
  ArrayView<double> _x;  // View of the user-supplied vector; stores the initial estimate and final solution.
  const int _n;          // _x.num().
  const Eval _eval;      // Callback function to evaluate both the value f and the gradient _grad at _x.
  int _max_neval{-1};    // Here, -1 is infinity.
  int _debug;            // 0 == no_output, 1 == show_final, 2 == show_each_iteration.
  std::function<void()> _iteration_callback;
  double _min_relative_decrease{0.};
  int _relative_decrease_window{1};
  std::optional<ConsoleProgress> _progress;
  double _first_relative_decrease{0.};  // Relative decrease over the first complete window, for the progress.
  void show_debug(const string& s, int iter, int neval, double f, double magg) {
    showf("NonlinearOptimization %s iter=%-3d neval=%-3d f=%.12g mag(g)=%.12g\n", s.c_str(), iter, neval, f, magg);
  }
  // Given the function values fs at the start and after each prior iteration, and the new value f.
  void update_progress(CArrayView<double> fs, double f, int neval) {
    if (!_progress) return;
    double progress = _max_neval > 0 ? double(neval) / _max_neval : 0.;
    if (_min_relative_decrease) {
      // The relative decrease r over the window fell roughly as the inverse square of the elapsed time in the fgfit
      // of Meshfit (Dec 2026, six surface reconstructions), so sqrt(1 / r) advances nearly uniformly; the first
      // window, before r is defined, gets a fixed share.  The progress was within .12 of the fraction of
      // evaluations, versus .33 for a logarithmic scale.
      constexpr double initial_share = .15;
      const int window = _relative_decrease_window, k = fs.num();  // k iterations are complete.
      double estimate = initial_share * k / window;
      if (k >= window) {
        const double r = (fs[k - window] - f) / abs(f), tol = _min_relative_decrease;
        if (!_first_relative_decrease) _first_relative_decrease = r;
        const double r0 = _first_relative_decrease;
        const double t = r0 > tol && r > tol ? (sqrt(r0 / r) - 1.) / (sqrt(r0 / tol) - 1.) : 1.;
        estimate = initial_share + (1. - initial_share) * clamp(t, 0., 1.);
      }
      progress = max(progress, estimate);
    }
    _progress->update(float(progress));
  }

  // ** Approach-dependent:
  // Limited-memory Broyden-Fletcher-Goldfarb-Shanno algorithm.
  // See: https://en.wikipedia.org/wiki/Limited-memory_BFGS
  // Liu, D. C.; Nocedal, J. (1989). "On the limited memory method for large scale optimization".
  //  Mathematical Programming B 45 (3): 503-528.  doi:10.1007/BF01589116.
  // Nocedal (1980).  "Updating quasi-Newton matrices with limited storage".
  //  Mathematics of Computation 35(151), 773-782.  doi:10.1090/S0025-5718-1980-0572855-7.
  // Useful: https://web.archive.org/web/20231002054213/https://aria42.com/blog/2014/12/understanding-lbfgs
  // (e.g. fortran implementation in https://users.iems.northwestern.edu/~nocedal/lbfgs.html
  //   and threadsafe C version in https://github.com/chokkan/liblbfgs )
  // The search direction -H * g is a linear combination of g and the stored vectors s_k and y_k, so the two-loop
  //  recursion of [Nocedal 1980] is evaluated on the coefficients of that combination, using the dot products among
  //  these vectors (as in the "vector-free" L-BFGS of Chen et al. 2014).  Each iteration then makes only two passes
  //  over the stored vectors: one to store the new pair and compute its dot products (and those of g), and one to
  //  form the direction.  The stored vectors are single-precision, which halves the memory traffic; all sums are
  //  double-precision.  The passes are parallelized over blocks of fixed size, and the partial sums of the blocks are
  //  accumulated in order, so the results are independent of the number of threads.
  static constexpr int k_m = 6;  // Number of stored prior steps and gradient differences; recommended range 3..7.
  static constexpr int k_block_size = 4096;  // Number of elements per block of the parallel passes.
  const double _eps = 1e-6;  // mag(_g) < _eps*max(1., mag(_x)); default 1e-5 in github.com/chokkan/liblbfgs.
  Array<double> _g;          // The current gradient.
  Array<double> _gprev;      // The gradient at the start of the line search.
  Array<double> _xinit;      // Value of _x at the start of the line search.
  Array<double> _p;          // The search direction.
  // Stored vectors: the last k_m search steps (s_k = x_k - x_{k-1}) in rows 0..k_m-1 and the corresponding gradient
  //  differences (y_k = g_k - g_{k-1}) in rows k_m..2*k_m-1.
  Matrix<float> _hist;
  using VecH = Vec<double, 2 * k_m>;  // A value for each row of _hist.
  Vec<VecH, 2 * k_m> _gram{};         // Dot products among the rows of _hist.
  VecH _hist_g{};                     // Dot products of the rows of _hist with _g.
  NonlinearOptimization(void*, ArrayView<double> x, Eval eval)
      : _x(std::move(x)), _n(_x.num()), _eval(eval), _g(_n), _gprev(_n), _xinit(_n), _p(_n), _hist(V(2 * k_m, _n)) {
    assertx(_n > 0);
    for_int(k, 2 * k_m) fill(_hist[k], 0.f);  // The dot products computed with the unused rows are then defined.
  }
  [[nodiscard]] int num_blocks() const { return (_n + k_block_size - 1) / k_block_size; }
  // Evaluates func(i0, i1) over the blocks [i0, i1) in parallel, given the cycles per element.
  template <typename Func> void for_blocks(uint64_t cycles_per_elem, const Func& func) const {
    parallel_for({.cycles_per_elem = cycles_per_elem * k_block_size}, range(num_blocks()),
                 [&](const int b) { func(b * k_block_size, min(_n, (b + 1) * k_block_size)); });
  }
  // Returns the sum over the blocks of func(i0, i1), accumulated in the order of the blocks.
  template <typename Func> [[nodiscard]] double sum_blocks(uint64_t cycles_per_elem, const Func& func) const {
    Array<double> sums(num_blocks());
    for_blocks(cycles_per_elem, [&](int i0, int i1) { sums[i0 / k_block_size] = func(i0, i1); });
    double sum = 0.;
    for (const double s : sums) sum += s;
    return sum;
  }
  [[nodiscard]] double dot_blocks(CArrayView<double> a, CArrayView<double> b) const {
    return sum_blocks(2, [&](int i0, int i1) {
      double sum = 0.;
      for_intL(i, i0, i1) sum += a[i] * b[i];
      return sum;
    });
  }
  // Returns whether mag(_g) is negligible relative to max(1., mag(_x)).
  [[nodiscard]] bool converged() const { return sqrt(dot_blocks(_g, _g) / max(dot_blocks(_x, _x), 1.)) <= _eps; }
  // Backtracking line search to find approximate minimum of f=_eval() along direction _p, whose dot product with
  //  the gradient is gp, with initial step size alpha.  Updates number of evaluations neval.  Returns success.
  [[nodiscard]] bool line_search(double& f, double gp, double& alpha, int& neval, int iter) {
    // https://en.wikipedia.org/wiki/Backtracking_line_search
    const double finit = f;  // The initial f.
    const double c = .5;     // Factor for the Armijo-Goldstein condition.
    const double tau = .5;   // Backtracking factor (used in a geometric sequence on alpha).
    assertx(gp < 0.);        // Must be a descent direction.
    for (;;) {
      for_blocks(2, [&](int i0, int i1) { for_intL(i, i0, i1) _x[i] = _xinit[i] + alpha * _p[i]; });
      f = _eval(_g);  // Evaluate both the objective f and its gradient _g at _x.
      neval++;
      if (_debug >= 2) show_debug("", iter, neval, f, mag(_g));
      // The Armijo-Goldstein condition.  For the exact minimizer of a quadratic along the search direction (e.g.,
      // the first L-BFGS step with alpha == 1 on a quadratic), it holds with equality when c == .5, so a tolerance
      // at the level of roundoff keeps rounding from rejecting it.
      if (finit - f >= -alpha * (c * gp) - 1e-12 * abs(finit)) return true;
      alpha *= tau;
      if (alpha < 1e-10) {
        Warning("line_search fails to converge");
        return false;
      }
    }
  }
  // Store the step alpha * _p and the gradient difference _g - _gprev into the rows ic and k_m + ic of _hist, and
  //  update the dot products among the rows of _hist and with _g.
  void store_pair(int ic, double alpha) {
    struct Dots {
      VecH s{}, y{}, g{};
    };
    Array<Dots> block_dots(num_blocks());
    float* const sn = _hist[ic].data();
    float* const yn = _hist[k_m + ic].data();
    constexpr int k_subblock_size = 512;  // The new pair and _g in a subblock remain in the L1 cache.
    for_blocks(8 * k_m, [&](int i0, int i1) {
      Dots& dots = block_dots[i0 / k_block_size];
      for (int j0 = i0; j0 < i1; j0 += k_subblock_size) {
        const int j1 = min(j0 + k_subblock_size, i1);
        for_intL(i, j0, j1) sn[i] = float(alpha * _p[i]), yn[i] = float(_g[i] - _gprev[i]);
        for_int(k, 2 * k_m) {
          const float* const h = _hist[k].data();
          double ds = 0., dy = 0., dg = 0.;
          for_intL(i, j0, j1) {
            const double hi = h[i];
            ds += hi * sn[i], dy += hi * yn[i], dg += hi * _g[i];
          }
          dots.s[k] += ds, dots.y[k] += dy, dots.g[k] += dg;
        }
      }
    });
    Dots dots;
    for (const Dots& d : block_dots) dots.s += d.s, dots.y += d.y, dots.g += d.g;
    for_int(k, 2 * k_m) {
      _gram[k][ic] = _gram[ic][k] = dots.s[k];
      _gram[k][k_m + ic] = _gram[k_m + ic][k] = dots.y[k];
    }
    _hist_g = dots.g;
  }
  bool solve_i() {
    int ic = 0;            // Index of the next pair in the circular buffer of _hist.
    int npairs = 0;        // Number of pairs (s_k, y_k) stored in the circular buffer, at most k_m.
    double f = _eval(_g);  // Evaluate both the objective f and its gradient _g at _x.
    int neval = 1;         // Number of times that _eval is called.
    if (converged()) {     // Already converged, e.g. at a stationary point?
      if (_debug >= 1) show_debug("converged", 0, neval, f, mag(_g));
      return true;
    }
    const double magg2 = dot_blocks(_g, _g);
    // The initial search direction.
    for_blocks(8, [&](int i0, int i1) { for_intL(i, i0, i1) _p[i] = -_g[i]; });
    double gp = -magg2;               // The dot product of _g and _p.
    double alpha = 1. / sqrt(magg2);  // The initial step size.
    // Scale of the initial inverse Hessian; then set from the latest stored pair.
    double gamma = alpha;
    Vec<double, k_m> rho{};  // Scalars \rho from [Nocedal 1980].
    Array<double> fs{f};     // The function value at the start and after each iteration.
    for_int(iter, 1000) {
      std::swap(_gprev, _g);  // Archive the current gradient.
      _xinit.assign(_x);      // The initial _x of the line search.
      if (!line_search(f, gp, alpha, neval, iter)) {
        if (_debug >= 1) show_debug("line_search_failed", iter, neval, f, mag(_g));
        return false;
      }
      if (_iteration_callback) _iteration_callback();
      update_progress(fs, f, neval);
      if (_max_neval >= 0 && neval >= _max_neval) {  // Reached the maximum number of function evaluations?
        if (_debug >= 1) show_debug("max_neval", iter, neval, f, mag(_g));
        return true;
      }
      if (converged()) {  // Numerically converged?
        if (_debug >= 1) show_debug("converged", iter, neval, f, mag(_g));
        return true;
      }
      fs.push(f);
      if (_min_relative_decrease && fs.num() > _relative_decrease_window &&
          fs[fs.num() - 1 - _relative_decrease_window] - f < _min_relative_decrease * abs(f)) {
        if (_debug >= 1) show_debug("small_decrease", iter, neval, f, mag(_g));
        return true;
      }
      store_pair(ic, alpha);
      const double ys = _gram[ic][k_m + ic], yy = _gram[k_m + ic][k_m + ic], ss = _gram[ic][ic];
      // The backtracking line search does not enforce the curvature condition (dot(y, s) > 0), so keep the new pair
      // only if it satisfies it; otherwise the updated Hessian approximation would not be positive definite, and the
      // new search direction need not be a descent direction.  A rejected pair is overwritten by the next one; as it
      // replaced the oldest pair if the buffer was full, that pair is no longer used.
      if (ys > 1e-10 * sqrt(yy * ss)) {
        rho[ic] = 1. / ys;
        gamma = ys / yy;
        ic = my_mod(ic + 1, k_m);  // Roll the circular buffer.
        npairs = min(npairs + 1, k_m);
      } else {
        npairs = min(npairs, k_m - 1);
        if (_debug >= 2) showf("NonlinearOptimization iter=%-3d skips the update with dot(y, s)=%g\n", iter, ys);
      }
      // Compute the coefficients (cg, c) of the direction -H*_g = cg * _g + sum_k c[k] * _hist[k] using the two-loop
      //  recursion of [Nocedal 1980].
      double cg = -1.;
      VecH c{};
      Vec<double, k_m> alphak{};
      const auto dot_with_direction = [&](int k) {  // Dot product of _hist[k] with the current combination.
        double sum = cg * _hist_g[k];
        for_int(j, 2 * k_m) if (c[j]) sum += c[j] * _gram[k][j];
        return sum;
      };
      int j = ic;
      for_int(i, npairs) {
        j = my_mod(j - 1, k_m);
        alphak[j] = rho[j] * dot_with_direction(j);
        c[k_m + j] -= alphak[j];
      }
      cg *= gamma;
      c *= gamma;
      for_int(i, npairs) {
        const double beta = rho[j] * dot_with_direction(k_m + j);
        c[j] += alphak[j] - beta;
        j = my_mod(j + 1, k_m);
      }
      // Form the new search direction and its dot product with the gradient.
      gp = sum_blocks(2 * k_m, [&](int i0, int i1) {
        for_intL(i, i0, i1) _p[i] = cg * _g[i];
        for_int(k, 2 * k_m) {
          if (!c[k]) continue;
          const float* const h = _hist[k].data();
          const double ck = c[k];
          for_intL(i, i0, i1) _p[i] += ck * h[i];
        }
        double sum = 0.;
        for_intL(i, i0, i1) sum += _p[i] * _g[i];
        return sum;
      });
      alpha = 1.;  // The new step size.
    }
    assertnever("NonlinearOptimization fails unexpectedly");
  }
};

// Template deduction guide:
template <typename Eval> NonlinearOptimization(ArrayView<double>, Eval) -> NonlinearOptimization<Eval>;

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_NONLINEAROPTIMIZATION_H_
