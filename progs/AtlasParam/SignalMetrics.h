// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASPARAM_SIGNALMETRICS_H_
#define MESH_PROCESSING_ATLASPARAM_SIGNALMETRICS_H_

#include "libHh/GMesh.h"
#include "progs/AtlasParam/AtlasMapper.h"
#include "progs/AtlasSample/SignalSamplers.h"

namespace hh {

// Computation of the integrated metric tensor (IMT) of a surface signal on each face of a mesh, for
// signal-specialized parameterization [Sander et al. 2002, Section 3.3].

// Returns the IMT on each face of `mesh` (indexed by face id) of a signal that is linearly interpolated from
// per-wedge attributes: `signal_name` is either "rgb" or "normal".  The signal "position" (the surface position
// itself) gives the geometric metric, which is useful for validation.
[[nodiscard]] Array<AtlasMapper::FaceEdgeMetric> compute_wedge_signal_metrics(const AWMesh& mesh,
                                                                              const string& signal_name);

// Returns the IMT on each face of `mesh` of a general signal, by numerical integration: the face is regularly
// subdivided into 4^num_subdivisions subtriangles, the signal is evaluated at all the subdivision vertices (using
// normals interpolated from the wedge normals), and the IMTs of the resulting piecewise linear signal are summed.
[[nodiscard]] Array<AtlasMapper::FaceEdgeMetric> compute_sampled_signal_metrics(const AWMesh& mesh,
                                                                                int num_subdivisions,
                                                                                const SignalSampler& sampler);

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASPARAM_SIGNALMETRICS_H_
