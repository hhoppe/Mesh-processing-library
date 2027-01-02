// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_MESHSIMPLIFY_QEM_H_
#define MESH_PROCESSING_MESHSIMPLIFY_QEM_H_

#include "libHh/Array.h"
#include "libHh/Matrix.h"

namespace hh {

// Quadric error metric used in mesh simplification, for vectors of a dimension known only at runtime.  This is the
// abstract base class of Qem<T, n>, where n is the dimension.  All the quadrics in an operation must have the same n.
template <typename T> class BaseQem : noncopyable {
  using type = BaseQem<T>;

 public:
  virtual ~BaseQem() = default;
  virtual void set_zero() = 0;
  virtual void copy(const type& qem) = 0;
  virtual void add(const type& qem) = 0;
  virtual void scale(float f) = 0;

  // Create:
  virtual void set_d2_from_plane(const float* dir, float d) = 0;  // Requires: dir * p + d == 0 !
  // [Garland and Heckbert.  Simplifying surfaces with color and texture using quadric error metrics.  1998]
  virtual void set_distance_gh98(const float* p0, const float* p1, const float* p2) = 0;
  // [Hoppe.  New quadric metric for simplifying meshes with appearance attributes.  1999]
  virtual void set_distance_hh99(const float* p0, const float* p1, const float* p2) = 0;

  // Evaluate:
  [[nodiscard]] virtual float evaluate(const float* p) const = 0;

  // Find the minimum:
  // For wedge-based mesh simplification, minimize the sum of multiple quadrics (*this == *ar_q[0]), one per wedge,
  // which share the position (the first 3 variables) but not the attributes (the remaining ones).
  // On input, minp[0] contains an initial position, toward which a weak attraction selects the solution if it is
  // not unique (e.g., in a planar neighborhood); thus it always succeeds.  If lf is not nullptr, it is a linear
  // functional constraint on the position x: dot(lf[0 .. 2], x) + lf[n] == 0.
  virtual void ar_compute_minp_regularized(CArrayView<unique_ptr<type>> ar_q, MatrixView<float> minp,
                                           const float* lf) const = 0;

  friend std::ostream& operator<<(std::ostream& os, const type& qem) { return qem.write(os), os; }

 private:
  virtual void write(std::ostream& os) const = 0;
};

template <typename T, int n> class Qem : public BaseQem<T> {
  using type = Qem<T, n>;
  using base = BaseQem<T>;

 public:
  void set_zero() override;
  void copy(const base& qem) override;
  void add(const base& qem) override;
  void scale(float f) override;
  void set_d2_from_plane(const float* dir, float d) override;
  void set_distance_gh98(const float* p0, const float* p1, const float* p2) override;
  void set_distance_hh99(const float* p0, const float* p1, const float* p2) override;
  [[nodiscard]] float evaluate(const float* p) const override;
  void ar_compute_minp_regularized(CArrayView<unique_ptr<base>> ar_q, MatrixView<float> minp,
                                   const float* lf) const override;

 private:
  // Representing: qem_energy(v) = (v^T * _a * v) + (2 * _b * v) + _c.
  Vec<T, (n * (n + 1)) / 2> _a;  // Upper triangle of symmetric matrix.
  Vec<T, n> _b;
  T _c;

  static const type& downcast(const base& qem) {
    ASSERTXX(dynamic_cast<const type*>(&qem));
    return static_cast<const type&>(qem);
  }
  void write(std::ostream& os) const override;
};

template <typename T> HH_DECLARE_OSTREAM_EOL(BaseQem<T>);
template <typename T, int n> HH_DECLARE_OSTREAM_EOL(Qem<T, n>);

extern template class Qem<float, 3>;
extern template class Qem<double, 3>;
extern template class Qem<float, 6>;
extern template class Qem<double, 6>;
extern template class Qem<float, 9>;
extern template class Qem<double, 9>;

}  // namespace hh

#endif  // MESH_PROCESSING_MESHSIMPLIFY_QEM_H_
