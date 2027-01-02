// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "progs/MeshSimplify/Qem.h"

#include "libHh/MatrixOp.h"  // invert()
#include "libHh/RangeOp.h"
#include "libHh/Vec.h"

namespace hh {

template <typename T, int n> void Qem<T, n>::set_zero() {
  fill(_a, T{0});
  fill(_b, T{0});
  _c = T{0};
}

template <typename T, int n> void Qem<T, n>::copy(const base& qem_) {
  const type& qem = downcast(qem_);
  _a = qem._a;
  _b = qem._b;
  _c = qem._c;
}

template <typename T, int n> void Qem<T, n>::add(const base& qem_) {
  const type& qem = downcast(qem_);
  _a += qem._a;
  _b += qem._b;
  _c += qem._c;
}

template <typename T, int n> void Qem<T, n>::scale(float f) {
  _a *= T{f};
  _b *= T{f};
  _c *= T{f};
}

template <typename T, int n> void Qem<T, n>::set_d2_from_plane(const float* dir, float d) {
  // Qem = (dir^T * x - d) ^ 2
  // A = dir * dir^T
  // b = d * dir
  // c = square(d)
  {
    T* pa = _a.data();
    for_int(i, n) for_intL(j, i, n)* pa++ = T{dir[i]} * dir[j];
  }
  for_int(i, n) _b[i] = T{d} * dir[i];
  _c = square(T{d});
}

template <typename T, int n> void Qem<T, n>::set_distance_gh98(const float* p0, const float* p1, const float* p2) {
  Vec<T, n> e1, e2;
  // e1 = p1 - p0,  e2 = p2 - p0
  for_int(i, n) {
    e1[i] = T{p1[i]} - p0[i];
    e2[i] = T{p2[i]} - p0[i];
  }
  // Now orthonormalize {e1, e2}.
  {
    // e1_nor = e1.normalize()
    T a;
    a = T{0};
    for_int(c, n) a += square(e1[c]);
    if (!assertw(a)) {
      set_zero();
      return;
    }
    a = T{1} / sqrt(a);
    for_int(c, n) e1[c] *= a;
    // e2_nor = (e2 - dot(e2, e1_nor) * e1).normalize()
    a = T{0};
    for_int(c, n) a += e1[c] * e2[c];
    for_int(c, n) e2[c] -= a * e1[c];
    a = T{0};
    for_int(c, n) a += square(e2[c]);
    if (!assertw(a)) {
      set_zero();
      return;
    }
    a = T{1} / sqrt(a);
    for_int(c, n) e2[c] *= a;
  }
  // From Garland & Heckbert paper in Visualization 98 [G&H98]:
  // A = I - e1 * e1^T - e2 * e2^T
  // b = dot(p, e1) * e1 + dot(p, e2) * e2 - p
  // c = dot(p, p) - square(dot(p, e1)) - square(dot(p, e2))
  {
    T* pa = _a.data();
    for_int(i, n) {
      *pa++ = T{1} - e1[i] * e1[i] - e2[i] * e2[i];
      for_intL(j, i + 1, n) { *pa++ = T{0} - e1[i] * e1[j] - e2[i] * e2[j]; }
    }
  }
  const float* p = p0;
  T dot_p_e1 = T{0}, dot_p_e2 = T{0}, dot_p_p = T{0};
  for_int(i, n) {
    dot_p_e1 += p[i] * e1[i];
    dot_p_e2 += p[i] * e2[i];
    dot_p_p += square(T{p[i]});
  }
  for_int(i, n) _b[i] = dot_p_e1 * e1[i] + dot_p_e2 * e2[i] - p[i];
  _c = dot_p_p - square(dot_p_e1) - square(dot_p_e2);
}

template <typename T, int n> void Qem<T, n>::set_distance_hh99(const float* p0, const float* p1, const float* p2) {
  const int ngeom = 3, nattrib = n - ngeom;
  Vec<T, ngeom> nor;
  // Vector nor = cross(Point(p0[0], p0[1], p0[2]),
  //                    Point(p1[0], p1[1], p1[2]),
  //                    Point(p2[0], p2[1], p2[2]));
  // assertx(nor.normalize());
  {
    T p0x = p0[0], p0y = p0[1], p0z = p0[2];
    T v1x = p1[0] - p0x, v1y = p1[1] - p0y, v1z = p1[2] - p0z;
    T v2x = p2[0] - p0x, v2y = p2[1] - p0y, v2z = p2[2] - p0z;
    nor[0] = v1y * v2z - v1z * v2y;
    nor[1] = v1z * v2x - v1x * v2z;
    nor[2] = v1x * v2y - v1y * v2x;
    T sum2 = square(nor[0]) + square(nor[1]) + square(nor[2]);
    if (!assertw(sum2)) {
      set_zero();
      return;
    }
    T fac = T{1} / sqrt(sum2);
    nor[0] *= fac;
    nor[1] *= fac;
    nor[2] *= fac;
  }
  // Introduce the geometric error quadric component (adapted from set_d2_from_plane).
  {
    // float d = -dot(Point(p0[0], p0[1], p0[2]), nor);
    T d = -(p0[0] * nor[0] + p0[1] * nor[1] + p0[2] * nor[2]);
    {
      T* pa = _a.data();
      for_int(i, ngeom) {  // Note: only traverse the first ngeom rows.
        for_intL(j, i, ngeom) { *pa++ = nor[i] * nor[j]; }
        pa += nattrib;
      }
    }
    for_int(i, ngeom) _b[i] = nor[i] * d;
    _c = d * d;
  }
  // Introduce the scalar error quadric components.
  if (nattrib) {
    //  (  v0   1 )   (     )       ( s0 )
    //  (  v1   1 ) * ( g_s )   =   ( s1 )
    //  (  v2   1 )   (     )       ( s2 )
    //  (  n    0 )   ( d_s )       ( 0  )
    //
    // The rows are entered in world coordinates, so the conditioning of the system depends on the position and
    // scale of the mesh.  It is tempting to instead solve in a local frame (origin p0, scaled by an exact power of
    // two) so that the matrix entries lie in [0, 1], but that does not help: recovering the world-space offset
    // requires d_s = d_local - dot(g_s, p0), which reintroduces the very cancellation that the local frame
    // avoided, and the accumulated quadric is itself expressed in world coordinates (_b = d_s * g_s and
    // _c = square(d_s) are O(|p0|) and O(|p0|^2)).  Measured on demos/data/blob5.orig.m with -minqem, the local
    // frame perturbs the sequence of edge collapses but leaves both the L2 geometric error and its sensitivity to
    // a large translation of the mesh unchanged.
    // The system is solved in double precision (by inverting the matrix), because a float solve (as with LudLls)
    // gives inaccurate gradients for a thin face, whose matrix is nearly singular.
    Vec<double, 16> buffer;
    MatrixView<double> mat(buffer.data(), V(4, 4));
    for_int(c, 3) mat[0, c] = p0[c], mat[1, c] = p1[c], mat[2, c] = p2[c], mat[3, c] = nor[c];
    mat[0, 3] = 1., mat[1, 3] = 1., mat[2, 3] = 1., mat[3, 3] = 0.;
    if (!invert(mat, mat)) {
      // The 4x4 matrix has determinant +-2 * area, so the solve fails only if the face is degenerate.  Such a
      // face should not arise, because dihedral_penalty() in MeshSimplify.cpp rejects the edge collapses that
      // would create one.
      Warning("set_distance_hh99: invert() failed");
      // Geometric component OK; set qem to zero for scalars.
      for_int(si, nattrib) {
        {
          T* pa = _a.data();
          for_int(i, n) {
            for_intL(j, i, n) {
              if (j == ngeom + si) *pa = T{0};
              pa++;
            }
          }
        }
        _b[ngeom + si] = T{0};
      }
      return;
    }
    for_int(si, nattrib) {
      // The solution is the matrix inverse times the right-hand side (s0, s1, s2, 0).
      Vec4<double> sol;
      for_int(i, 4) sol[i] = mat[i, 0] * p0[ngeom + si] + mat[i, 1] * p1[ngeom + si] + mat[i, 2] * p2[ngeom + si];
      const Vec3<T> g_s = {T(sol[0]), T(sol[1]), T(sol[2])};
      const T d_s = T(sol[3]);
      {
        T* pa = _a.data();
        for_int(i, n) {
          for_intL(j, i, n) {
            if (j < ngeom)
              *pa += g_s[i] * g_s[j];
            else if (j == ngeom + si)
              *pa = i < ngeom ? -g_s[i] : i == ngeom + si ? T{1} : T{0};
            // (The non-modified *pa are set in other iterations of the "si" loop.)
            pa++;
          }
        }
      }
      for_int(i, ngeom) _b[i] += d_s * g_s[i];
      _b[ngeom + si] = -d_s;
      _c += square(d_s);
    }
  }
}

template <typename T, int n> float Qem<T, n>::evaluate(const float* p) const {
  // evaluation = v^T * A * v + 2 * b^T * v + c.
  T sum1 = T{0}, sum2 = T{0};
  {
    const T* pa = _a.data();
    for_int(i, n) {
      sum1 += *pa++ * square(T{p[i]});
      for_intL(j, i + 1, n) sum2 += *pa++ * T{p[i]} * p[j];
    }
  }
  for_int(i, n) sum2 += _b[i] * p[i];
  sum1 += _c;
  T sum = sum1 + sum2 * 2;
  return float(sum);
}

// The n x n linear system of each wedge (e.g., 6 x 6 with normals, or 9 x 9 with normals and colors) is reduced to
// a 3 x 3 system for the position by eliminating the attributes.  These 3 x 3 systems are summed over the wedges,
// which share the position, and the sum is solved for the optimal position.  Finally, back-substitution into the
// system of each wedge gives its optimal attributes.
// With set_distance_hh99(), the attributes are independent: their block of the matrix is a multiple of the
// identity, so eliminating an attribute affects only the equations of the position.  (For this special case,
// FitSystem in progs/MeshToPm/EcolEval.cpp does not form the n x n matrices.)  With set_distance_gh98(), they are
// coupled.
// The coordinates are relative to the initial position, because the 3 x 3 matrix is nearly singular along a planar
// surface, so with world coordinates the rounding errors of the right-hand side could exceed the attraction.
template <typename T, int n>
void Qem<T, n>::ar_compute_minp_regularized(CArrayView<unique_ptr<base>> ar_q, MatrixView<float> minp,
                                            const float* lf) const {
  assertx(ar_q[0].get() == this);
  const int nw = ar_q.num();
  assertx(minp.ysize() >= nw && minp.xsize() >= n);
  constexpr int ngeom = 3;
  constexpr double k_attraction = 1e-6;  // Fraction of the trace of the matrix; anything from 1e-9 to 1e-3 works.
  const Vec3<double> origin(minp[0, 0], minp[0, 1], minp[0, 2]);
  // The n equations of each wedge, which set the gradient of its quadric to zero; column n is the right-hand side.
  InlinedArray<SGrid<double, n, n + 1>, 4> systems(nw);
  Vec3<Vec3<double>> mat;
  fill(mat, Vec3<double>(0., 0., 0.));
  Vec3<double> rhs(0., 0., 0.);
  for_int(wi, nw) {
    const type& qem = downcast(*ar_q[wi]);
    auto& a = systems[wi];
    const T* pa = qem._a.data();
    for_int(i, n) for_intL(j, i, n) a[i, j] = a[j, i] = double(*pa++);
    for_int(i, n) {
      a[i, n] = -double(qem._b[i]);
      for_int(j, ngeom) a[i, n] -= a[i, j] * origin[j];
    }
    // Eliminate each attribute k from the equations of the position and of the subsequent attributes.
    Vec<double, n> diagonal;
    for_int(k, n) diagonal[k] = a[k, k];
    for_intL(k, ngeom, n) {
      if (a[k, k] <= 1e-12 * diagonal[k]) {  // The attribute is undetermined (e.g., all the faces are degenerate).
        a[k, k] = 0.;
        continue;
      }
      for_int(i, n) {
        if ((i >= ngeom && i <= k) || !a[i, k]) continue;  // (Zero if independent attributes.)
        const double factor = a[i, k] / a[k, k];
        for_int(j, n + 1) a[i, j] -= factor * a[k, j];
      }
    }
    for_int(i, ngeom) {
      for_int(j, ngeom) mat[i][j] += a[i, j];
      rhs[i] += a[i, n];
    }
  }
  const double attraction = k_attraction * (mat[0][0] + mat[1][1] + mat[2][2]);
  for_int(i, ngeom) mat[i][i] += attraction;
  const Vec3<Vec3<double>> adjugate(cross(mat[1], mat[2]), cross(mat[2], mat[0]), cross(mat[0], mat[1]));
  const double det = dot(mat[0], adjugate[0]);
  Vec3<double> offset(0., 0., 0.);  // The position relative to origin.
  if (det > 0.) {                   // Else all the faces are degenerate.
    const auto apply_inverse = [&](const Vec3<double>& v) {
      return Vec3<double>(dot(adjugate[0], v), dot(adjugate[1], v), dot(adjugate[2], v)) / det;
    };
    offset = apply_inverse(rhs);
    if (lf) {
      const Vec3<double> nor(lf[0], lf[1], lf[2]);
      const Vec3<double> u = apply_inverse(nor);
      offset -= u * ((dot(nor, offset + origin) + lf[n]) / dot(nor, u));
    }
  }
  for_int(wi, nw) {
    const auto& a = systems[wi];
    for_int(i, ngeom) minp[wi, i] = float(origin[i] + offset[i]);
    for (int k = n - 1; k >= ngeom; k--) {  // Back-substitution.
      if (!a[k, k]) continue;               // Keep the initial attribute.
      double value = a[k, n];
      for_int(j, ngeom) value -= a[k, j] * offset[j];
      for_intL(j, k + 1, n) value -= a[k, j] * minp[wi, j];
      minp[wi, k] = float(value / a[k, k]);
    }
  }
}

template <typename T, int n> void Qem<T, n>::write(std::ostream& os) const {
  os << "Qem{\n a={\n";
  const T* pa = _a.data();
  for_int(i, n) {
    for_int(j, i) os << "          ";
    for_intL(j, i, n) os << sform(" %-9.3g", *pa++);
    os << "\n";
  }
  os << "}\n b={\n";
  for_int(i, n) os << sform(" %-9.3g", _b[i]);
  os << "\n}\n c=" << sform(" %-9.3g", _c) << "\n}\n";
}

template class Qem<float, 3>;
template class Qem<double, 3>;
template class Qem<float, 6>;
template class Qem<double, 6>;
template class Qem<float, 9>;
template class Qem<double, 9>;

}  // namespace hh
