// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_SAC_H_
#define MESH_PROCESSING_LIBHH_SAC_H_

#include "libHh/Pool.h"

// A Sac reserves space just after a structure for additional storage requested by other program components.

#if 0
{
  class MVertex : public Sac<MVertex> {
    ...;

   public:
    HH_MAKE_SAC(MVertex);
  };
  //
  HH_SAC_ALLOCATE_FUNC(MVertex, Point, v_point);
  v_point(v) = Point(1.f, 2.f, 3.f);
  SHOW(v_point(v));

  using ArrayInt = Array<int>;
  HH_SACABLE(ArrayInt);
  HH_SAC_ALLOCATE_CD_FUNC(MVertex, ArrayInt, v_ar);  // CD means call constructor and destructor.
  v_ar(v).push(7);

  static int key_a = HH_SAC_ALLOCATE_CD(MVertex, A);
  sac_access<A>(v, key_a).b = 3;
}
#endif

namespace hh {

// Empty base class of a class T, i.e., "class T : public Sac<T>".  It manages the additional storage of each
// object of type T, which lies just after the object, i.e., at offset sizeof(T).  So an object without additional
// storage has no overhead, and the alignment of T increases only if some requested storage needs it (see
// sac_max_align()).
template <typename T> class Sac : noncopyable {  // Noncopyable for safety -- could be removed if careful.
  using Func = void (*)(void*);
  static constexpr int k_max = 50;

 public:
  // ** static
  template <typename T2> [[nodiscard]] static int sac_allocate() {
    const unsigned s = sizeof(T2);
    int k = size;
    const int align = alignof(T2);
    max_align = max(max_align, align);
    const int offset = int(sizeof(T));
    k = ((offset + k + align - 1) / align) * align - offset;  // Align the address, given that the object is aligned.
    if (0) SHOW(type_name<T>(), type_name<T2>(), s, size, align, max_align, k);
    size = k + s;
    return k;
  }
  template <typename T2> static int sac_allocate_cd(Func fcons, Func fdest) {
    const int k = sac_allocate<T2>();
    if (fcons) {
      assertx(cnum < k_max);
      HH_ASSUME(cnum < k_max);
      ckeys[cnum] = k;
      cfuncs[cnum] = fcons;
      cnum++;
    }
    if (fdest) {
      assertx(dnum < k_max);
      HH_ASSUME(dnum < k_max);
      dkeys[dnum] = k;
      dfuncs[dnum] = fdest;
      dnum++;
    }
    return k;
  }
  [[nodiscard]] static int sac_size() { return size; }
  [[nodiscard]] static int sac_max_align() { return max_align; }

  // ** per-object
  [[nodiscard]] void* sac_storage(int k) { return reinterpret_cast<uint8_t*>(static_cast<T*>(this)) + sizeof(T) + k; }

 protected:
  Sac() {
    if (cnum) call_funcs(cnum, ckeys, cfuncs);
  }
  ~Sac() {
    if (dnum) call_funcs(dnum, dkeys, dfuncs);
  }

 private:
  void call_funcs(int num, int akeys[], Func afuncs[]) { for_int(i, num) afuncs[i](sac_storage(akeys[i])); }
  static int size;
  static int max_align;
  // Cannot use Arrays here because their constructors might not yet be called at initialization time!
  static int cnum;
  static int ckeys[k_max];
  static Func cfuncs[k_max];
  static int dnum;
  static int dkeys[k_max];
  static Func dfuncs[k_max];
};

template <typename T> int Sac<T>::size = 0;
template <typename T> int Sac<T>::max_align = alignof(T);
template <typename T> int Sac<T>::cnum = 0;
template <typename T> int Sac<T>::ckeys[k_max] = {};
template <typename T> Sac<T>::Func Sac<T>::cfuncs[k_max] = {};
template <typename T> int Sac<T>::dnum = 0;
template <typename T> int Sac<T>::dkeys[k_max] = {};
template <typename T> Sac<T>::Func Sac<T>::dfuncs[k_max] = {};

#define HH_MAKE_SAC(T)                                                                 \
  static void* operator new(size_t s) {                                                \
    ASSERTX(s == sizeof(T));                                                           \
    const int alignment = hh::Sac<T>::sac_max_align();                                 \
    return assertx(hh::aligned_malloc(alignment, sizeof(T) + hh::Sac<T>::sac_size())); \
  }                                                                                    \
  static void operator delete(void* p, size_t) { hh::aligned_free(p); }                \
  HH_EAT_SEMICOLON

#define HH_MAKE_POOLED_SAC(T)                                                                             \
  static void* operator new(size_t s) {                                                                   \
    ASSERTX(s == sizeof(T));                                                                              \
    const int alignment = hh::Sac<T>::sac_max_align();                                                    \
    return pool.alloc_size(alignment, sizeof(T) + hh::Sac<T>::sac_size());                                \
  }                                                                                                       \
  static void operator delete(void* p, size_t) { pool.free_size(p, sizeof(T) + hh::Sac<T>::sac_size()); } \
  static void* operator new[](size_t) = delete;                                                           \
  static void operator delete[](void*, size_t) = delete;                                                  \
  HH_POOL_ALLOCATION_3(T)

#define HH_SACABLE(T)                                   \
  static void sac_construct_##T(void* p) { new (p) T; } \
  static void sac_destruct_##T(void* p) {               \
    hh::dummy_use(p);                                   \
    static_cast<T*>(p)->~T();                           \
  }                                                     \
  HH_EAT_SEMICOLON

template <typename T, typename T2> T& sac_access(T2& ob, int key) {
  ASSERTX(ob != nullptr);
  return *reinterpret_cast<T*>(ob->sac_storage(key));
}

#define HH_SAC_ALLOCATE_CD(sac, type) hh::Sac<sac>::sac_allocate_cd<type>(&sac_construct_##type, &sac_destruct_##type)

#define HH_SAC_ALLOCATE(sac, type) hh::Sac<sac>::sac_allocate<type>()

#define HH_SAC_ALLOCATE_FUNC(sac, type, accessfunc)                               \
  static int HH_ID(accessfunc) = HH_SAC_ALLOCATE(sac, type);                      \
  type& accessfunc(sac* e) { return hh::sac_access<type>(e, HH_ID(accessfunc)); } \
  HH_EAT_SEMICOLON

#define HH_SAC_ALLOCATE_CD_FUNC(sac, type, accessfunc)                            \
  static int HH_ID(accessfunc) = HH_SAC_ALLOCATE_CD(sac, type);                   \
  type& accessfunc(sac* e) { return hh::sac_access<type>(e, HH_ID(accessfunc)); } \
  HH_EAT_SEMICOLON

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_SAC_H_
