// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_PROGS_MESHTOPM_ROUNDTRIP_H_
#define MESH_PROCESSING_PROGS_MESHTOPM_ROUNDTRIP_H_

#include "libHh/PMesh.h"
#include "progs/MeshToPm/WorkMesh.h"

namespace hh {

// A copy of the full mesh of a progressive mesh, identified by original vertex labels, to verify its round trip.
struct RoundTripReference {
  Array<int> original_labels;  // For each vertex.
  Array<Point> points;         // For each vertex.
  struct Face {
    Vec3<int> labels;  // Original vertex labels, rotated so that the smallest is first.
    Vec3<PmWedgeAttrib> attribs;
    Vec3<int> wedges;  // Wedge indices (in the reference mesh, or in the refined progressive mesh).
    int matid;
  };
  Array<Face> faces;  // Sorted by labels.
  Materials materials;
  int num_wedges{0};  // Number of distinct wedges.
};

[[nodiscard]] RoundTripReference make_round_trip_reference(const WorkMesh& mesh);

// Refine the progressive mesh to full resolution and verify that it reproduces the reference: the same faces,
// materials, and wedge partition, and the same positions and wedge attributes within a rounding tolerance.  Prints
// a summary line starting with "roundtrip: ok", or dies.
void check_round_trip(const PMesh& pmesh, const RoundTripReference& ref, CArrayView<int> pm_original_labels);

}  // namespace hh

#endif  // MESH_PROCESSING_PROGS_MESHTOPM_ROUNDTRIP_H_
