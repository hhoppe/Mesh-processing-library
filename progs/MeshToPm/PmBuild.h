// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_PMBUILD_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_PMBUILD_H_

#include <vector>

#include "libHh/PMesh.h"
#include "progs/MeshToPm/EcolEval.h"
#include "progs/MeshToPm/WorkMesh.h"

namespace hh {

// A vsplit in compact form: for a half-edge collapse, vad_small and the residuals are zero, and its wedge attribute
// deltas are stored contiguously in PmRecorder::wad_values (their number is given by Vsplit::expected_wad_num()).
struct CompactVsplit {
  int flclw;  // An AWMesh face index until finalize_pm(), then the index in the progressive mesh.
  Vector vad_large;
  short vlr_offset1;
  ushort code;  // Its VSINDEX bits hold the AWMesh corner of vs in face flclw until finalize_pm().
  ushort fl_matid, fr_matid;
};

// Records the vsplits that undo the edge collapses, from the full mesh given to start_recording().
struct PmRecorder {
  PMeshInfo info;                // Describes the full mesh.
  int num_faces_at_start{0};     // Number of faces of the full mesh.
  int num_faces_removed{0};      // Number of faces removed by the recorded collapses so far.
  Array<CompactVsplit> vsplits;  // In collapse order (the reverse of the progressive mesh order).
  // The wedge attribute deltas of all the vsplits, each as wad_stride() floats: dnormal, then drgb if
  // info._has_rgb, then duv if info._has_uv.  (It is a std::vector because it may exceed the int size of an Array.)
  std::vector<float> wad_values;
  [[nodiscard]] int wad_stride() const { return 3 + (info._has_rgb ? 3 : 0) + (info._has_uv ? 2 : 0); }
  Array<int> removed_original_labels;  // For each recorded collapse, the original label of vt.
  // Returns the full form of vsplits[i], whose wedge attribute deltas end at the given delta index.
  [[nodiscard]] Vsplit vsplit(int i, int wad_end) const;
  // Call func(Vsplit&&) on the full form of each vsplit, in progressive mesh order (the reverse of collapse order).
  template <typename Func> void for_each_vsplit_in_pm_order(Func func) const {
    int wad_end = assert_narrow_cast<int>(wad_values.size() / wad_stride());
    for (int i = vsplits.num() - 1; i >= 0; --i) {
      Vsplit vspl = vsplit(i, wad_end);
      wad_end -= vspl.ar_wad.num();
      func(std::move(vspl));
    }
    assertx(wad_end == 0);
  }
};

// Start the recording (in an empty recorder) with the current live mesh as the full mesh.
void start_recording(const WorkMesh& mesh, PmRecorder& recorder);

// Perform the collapse.  If recorder is non-null, append the vsplit that undoes it (which requires that vs keeps
// its position).
void collapse(WorkMesh& mesh, const EcolConfig& config, PmRecorder* recorder);

// Finish the recording: set the base mesh (the live mesh), the information, and the flclw and vs_index of the
// recorded vsplits.
void finalize_pm(const WorkMesh& mesh, PmRecorder& recorder, AWMesh& base_mesh, PMeshInfo& info);

// Write the progressive mesh, generating its vsplits from the (finalized) recorder.
void write_pm(std::ostream& os, const AWMesh& base_mesh, const PMeshInfo& info, const PmRecorder& recorder);

// Fill the (empty) progressive mesh from the (finalized) recorder.
void make_pmesh(const AWMesh& base_mesh, const PMeshInfo& info, const PmRecorder& recorder, PMesh& pmesh);

// Returns the original labels of the vertices of the progressive mesh, in its vertex order: those of the base
// mesh, then those created by the vsplits (none if recorder is null).
[[nodiscard]] Array<int> pm_original_labels(const WorkMesh& mesh, const PmRecorder* recorder);

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_PMBUILD_H_
