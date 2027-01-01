// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "progs/MeshToPm/MeshSimplifier.h"

#include "libHh/ConsoleProgress.h"
#include "libHh/Geometry.h"
#include "libHh/Parallel.h"
#include "libHh/RangeOp.h"
#include "progs/MeshToPm/EcolEval.h"
#include "progs/MeshToPm/PmBuild.h"

namespace hh {

namespace {

// Returns the canonical edges of the live mesh: each interior edge once (from its lower-indexed face), each
// boundary edge from its face.
Array<EdgeHandle> canonical_edges(const WorkMesh& mesh) {
  Array<EdgeHandle> edges;
  for_int(f, mesh._faces.num()) {
    if (!mesh.face_alive(f)) continue;
    for_int(j, 3) {
      const int fn = mesh.opp_face(f, j);
      if (fn < 0 || f < fn) edges.push(EdgeHandle{f, j});
    }
  }
  return edges;
}

// Returns the number of boundary vertices of each chart (material), for min_chart_bnd_vertices.
Array<int> chart_boundary_vertex_counts(const WorkMesh& mesh) {
  Array<int> counts(mesh._materials.num(), 0);
  for_int(v, mesh._vertices.num()) {
    if (!mesh.vertex_alive(v)) continue;
    for (const int chart : charts_with_boundary_vertex(mesh, v)) counts[chart]++;
  }
  return counts;
}

// Returns the context of evaluate_ecol() for a current mesh with num_faces faces, to which anorfac adapts.
EcolContext make_context(const MeshSimplifier::Options& options, float diam, double area, int num_faces,
                         const Array<int>* chart_num_boundary_vertices) {
  assertx(diam > 0.f && area > 0.);
  EcolContext context;
  context.diam = diam;
  context.colfac = options.colfac;
  context.norfac = options.anorfac ? options.anorfac * float(sqrt(area / num_faces)) / diam : options.norfac;
  context.facenorfac = options.facenorfac;
  context.chart_num_boundary_vertices = chart_num_boundary_vertices;
  return context;
}

// Returns an estimate of the rms distance between the original and simplified meshes, for the given distance_sum.
// Each collapse contributes only the distance from the current mesh, at the new vertex.  Nonetheless, the square
// root of the mean is nearly proportional to the distance measured by MeshDistance: the factors below are
// empirical, and vary by about 10% (or 20% without fit) over models, numbers of faces, and values of norfac.
[[nodiscard]] double estimated_distance(double distance_sum, double area, bool fit) {
  const double factor = fit ? 3.1 : 2.6;
  return sqrt(distance_sum / area) / factor;
}

}  // namespace

MeshSimplifier::MeshSimplifier(WorkMesh&& mesh) : _mesh(std::move(mesh)) {
  const Bbox<float, 3> bbox = _mesh.bbox();
  _diam = assertx(bbox.max_side());
  _diagonal = dist(bbox[0], bbox[1]);
  for_int(f, _mesh._faces.num()) if (_mesh.face_alive(f)) _area += .5 * mag(get_normal_dir(_mesh.face_points(f)));
}

MeshSimplifier::~MeshSimplifier() = default;

// The sweeps are as in MeshSimplify's parallel_optimize(): evaluate all edges, sort them by cost, and collapse the
// cheapest ones whose neighborhoods are unaffected by the preceding collapses of the sweep.
void MeshSimplifier::simplify(const Options& options) {
  assertx(!_finalized);
  WorkMesh& mesh = _mesh;
  const int nfaces = options.nfaces, nvertices = options.nvertices, verb = options.verb;
  const float maxqemdist = options.maxqemdist;
  if (options.min_chart_bnd_vertices) assertx(options.strict_sharp >= 2);
  if (options.minaps && !mesh._has_uv) assertnever("MeshSimplifier: minaps requires uv coordinates");
  if (options.minaps && maxqemdist) assertnever("MeshSimplifier: maxqemdist is incompatible with minaps");
  if (options.fit) {
    if (recording()) assertnever("MeshSimplifier: fit is not supported while recording a progressive mesh");
    if (options.minaps) assertnever("MeshSimplifier: fit is incompatible with minaps");
    if (options.strict_sharp >= 2) assertnever("MeshSimplifier: fit is incompatible with strict_sharp 2");
  }
  if (options.strict_sharp == 2) {  // As in MeshSimplify's optimize().
    for_int(f, mesh._faces.num()) {
      if (!mesh.face_alive(f)) continue;
      Vec3<int> fn;
      for_int(j, 3) {
        const int fj = mesh.opp_face(f, j);
        fn[j] = fj < 0 ? -1 : fj;
      }
      if (strict_mat_neighbors(mesh, f, fn)) continue;
      if (int(fn[0] < 0) + int(fn[1] < 0) + int(fn[2] < 0) >= 2)
        Warning("Valence 2 vertex on boundary will be degenerate");
      else
        assertnever("!strict_mat_neighbors prior to optimize()");
    }
  }
  Array<int> chart_num_boundary_vertices;  // For min_chart_bnd_vertices: the boundary vertex count of each chart.
  if (options.min_chart_bnd_vertices) chart_num_boundary_vertices = chart_boundary_vertex_counts(mesh);
  int num_live_faces = mesh.num_live_faces(), num_live_vertices = mesh.num_live_vertices();
  const int orig_nfaces = num_live_faces, orig_nvertices = num_live_vertices;
  ConsoleProgress cprogress;
  int num_sweeps = 0;
  EcolContext context;
  struct EdgeCost {
    EdgeHandle e;
    float cost;
    float distance_sum;  // As in EcolResult, for maxqemdist.
    Vec2<int> vertices;  // The edge vertices, which remain valid even after a collapse destroys the edge.
  };
  const auto edge_less = [](const EdgeCost& ec1, const EdgeCost& ec2) {
    if (ec1.cost != ec2.cost) return ec1.cost < ec2.cost;
    if (ec1.e.f != ec2.e.f) return ec1.e.f < ec2.e.f;
    return ec1.e.j < ec2.e.j;
  };
  const auto distance = [&](double distance_sum) { return estimated_distance(distance_sum, _area, options.fit); };
  const double max_distance = maxqemdist * _diagonal;
  bool reached_max_distance = false;
  Array<EdgeCost> edge_costs;  // Sorted (at least its prefix); its capacity is reused across sweeps.
  // Each collapse marks its neighborhood in vertex_changed.  An edge without a marked vertex keeps its cost in the
  // next sweep, unless the cost depends on something else: on the number of faces (anorfac), on the counts of
  // chart_num_boundary_vertices, or on the degrees of the vertices opposite the edge (bndfac).
  Array<bool> vertex_changed(mesh._vertices.num(), true);  // Initially, all costs must be evaluated.
  const bool can_reuse_costs = !options.anorfac && !options.min_chart_bnd_vertices && !options.bndfac;
  // With strict_sharp 2, the legality also depends on the materials around the neighbors of the edge vertices, so
  // an edge can become legal when none of its vertices is marked.  (This is a precaution; no tested result depends
  // on it.)
  const bool can_reuse_illegal = options.strict_sharp < 2;
  for (;;) {
    if (verb == 1) {
      const float fraction =
          maxqemdist ? float(distance(_distance_sum) / max_distance)
          : nfaces   ? (orig_nfaces - float(num_live_faces)) / max(1.f, orig_nfaces - float(nfaces))
                     : (orig_nvertices - float(num_live_vertices)) / max(1.f, orig_nvertices - float(nvertices));
      cprogress.update(fraction);
    }
    if (num_live_faces <= nfaces || num_live_vertices <= nvertices || reached_max_distance) break;
    num_sweeps++;
    context = make_context(options, _diam, _area, num_live_faces, &chart_num_boundary_vertices);
    if (!can_reuse_costs) fill(vertex_changed, true);
    const auto is_changed = [&](const Vec2<int>& vertices) {
      return vertex_changed[vertices[0]] || vertex_changed[vertices[1]];
    };
    // Remove the edges with a marked vertex, because a collapse may have destroyed them.
    edge_costs.resize(edge_costs.num() - int(ranges::remove_if(edge_costs, is_changed, &EdgeCost::vertices).size()));
    if (edge_costs.capacity() > 3 * num_live_faces) edge_costs.shrink_to_fit();  // Release excessive capacity.
    // Place first the edges whose costs are reused, then those to evaluate: the illegal ones if they cannot be
    // reused, and the current edges with a marked vertex.
    const auto can_reuse = [&](const EdgeCost& edge_cost) { return can_reuse_illegal || edge_cost.cost < BIGFLOAT; };
    const int num_reused = edge_costs.num() - int(ranges::partition(edge_costs, can_reuse).size());
    for_int(f, mesh._faces.num()) {  // The canonical edges, as in canonical_edges() (without a separate array).
      if (!mesh.face_alive(f)) continue;
      for_int(j, 3) {
        const int fn = mesh.opp_face(f, j);
        if (!(fn < 0 || f < fn)) continue;
        const Vec2<int> vertices(mesh.vertex(f, mod3(j + 1)), mesh.vertex(f, mod3(j + 2)));
        if (is_changed(vertices)) edge_costs.push(EdgeCost{EdgeHandle{f, j}, 0.f, 0.f, vertices});
      }
    }
    parallel_for(edge_costs.slice(num_reused), [&](EdgeCost& edge_cost) {
      const EcolResult result = evaluate_ecol(mesh, edge_cost.e, options, context);
      edge_cost.cost = result.cost;
      edge_cost.distance_sum = float(result.distance_sum);
    });
    // We prepare a sorted prefix of num_prefix edges with lowest costs to be considered by the commit loop below.
    // The remaining edges are sorted only if the loop fails to collapse an edge in this prefix.
    // (The ordering is a strict total order, so the result equals that of a full sort.)
    // The value num_prefix is typically a fraction of the number of edges.  If we have a target mesh complexity,
    // the value is capped to the number of edge collapses still needed to reach that target, so that the last
    // sweeps become shorter and we behave more like a (high-quality) greedy sequential algorithm.
    const float k_fraction_edges = 0.15f;
    const int num_needed = min((num_live_faces - nfaces + 1) / 2, num_live_vertices - nvertices);
    int num_prefix = min({int(k_fraction_edges * edge_costs.num()), num_needed, edge_costs.num() - 1}) + 1;
    ranges::nth_element(edge_costs, edge_costs.begin() + num_prefix, edge_less);
    ranges::sort(edge_costs.begin(), edge_costs.begin() + num_prefix, edge_less);
    if (maxqemdist) {
      // The number of edge collapses needed to reach this target is unknown.  We estimate it as the number of
      // edges, in order of increasing cost, whose collapses would together reach the maximum distance, and
      // likewise cap the prefix to these edges.
      double distance_sum = _distance_sum;
      int num = 0;
      while (num < num_prefix && distance(distance_sum) <= max_distance)
        distance_sum += edge_costs[num++].distance_sum;
      num_prefix = num;
    }
    // Re-evaluate the prefix, retaining the best configurations.  The prefix is evaluated in chunks, each just
    // before it is reached; an edge whose vertices are unchanged by the preceding collapses of the sweep evaluates
    // as it would have at the start of the sweep, and the other edges are skipped.  Small chunks skip more edges.
    constexpr int k_chunk_size = 1 << 12;
    Array<EcolResult> chunk_results;
    int chunk_start = 0;
    fill(vertex_changed, false);
    const auto evaluate_chunk = [&](int start) {
      chunk_start = start;
      chunk_results.init(min(k_chunk_size, num_prefix - start));
      parallel_for(range(chunk_results.num()), [&](const int k) {
        const EdgeCost& edge_cost = edge_costs[start + k];
        if (edge_cost.cost < BIGFLOAT && !is_changed(edge_cost.vertices))
          chunk_results[k] = evaluate_ecol(mesh, edge_cost.e, options, context);
      });
    };
    // All the edges skipped so far are cheaper than the current one.  If a small fraction of the edges are skipped
    // and cheaper by orders of magnitude (as in a planar region, where the costs are nearly zero), end the sweep,
    // so that the next sweep first collapses what remains of these edges.
    const float k_fraction_skipped = 0.001f;
    const float k_max_cost_ratio = 1000.f;  // (The costs are compared without their offset.)
    const int skip_index = int(k_fraction_skipped * edge_costs.num());
    int num_skipped = 0;
    float max_cost = BIGFLOAT;
    int num_collapsed = 0;
    for_int(i, edge_costs.num()) {
      if (num_collapsed > 0 && i >= num_prefix) break;
      if (i == num_prefix && num_prefix < edge_costs.num())  // The rest of the edges is needed after all.
        std::sort(edge_costs.begin() + num_prefix, edge_costs.end(), edge_less);
      EdgeCost& edge_cost = edge_costs[i];
      if (edge_cost.cost == BIGFLOAT) break;
      if (num_live_faces <= nfaces || num_live_vertices <= nvertices) break;
      if (num_collapsed > 0 && edge_cost.cost > max_cost) break;
      if (is_changed(edge_cost.vertices)) {
        if (num_skipped++ == skip_index)
          max_cost = k_offset_cost + max(k_max_cost_ratio * (edge_cost.cost - k_offset_cost), k_offset_cost);
        continue;
      }
      if (i < num_prefix && i >= chunk_start + chunk_results.num()) evaluate_chunk(i);
      const EcolResult result = i < num_prefix ? std::move(chunk_results[i - chunk_start])
                                               : evaluate_ecol(mesh, edge_cost.e, options, context);
      // An evaluation in a later chunk can differ from that at the start of the sweep if it depends on something
      // outside the marked vertices (e.g., the chart counts of min_chart_bnd_vertices, or the degrees of vo1 and vo2
      // used by bndfac); the edge is then left to the next sweep, which evaluates it again.
      if (result.cost != edge_cost.cost) {
        assertx(!can_reuse_costs || !can_reuse_illegal);
        edge_cost.cost = BIGFLOAT;
        continue;
      }
      if (maxqemdist && distance(_distance_sum + result.distance_sum) > max_distance) {
        reached_max_distance = true;
        break;
      }
      const EcolConfig& config = result.config;
      if (options.min_chart_bnd_vertices) {
        // The counts may have changed since the evaluation, due to other collapses in the charts.
        const bool ok = ranges::none_of(charts_with_boundary_vertex(mesh, config.vt), [&](int chart) {
          return chart_num_boundary_vertices[chart] <= options.min_chart_bnd_vertices;
        });
        if (!ok) continue;
        for (const int chart : charts_with_boundary_vertex(mesh, config.vt)) chart_num_boundary_vertices[chart]--;
      }
      // With half-edge collapses, the faces of vs that are not adjacent to vt are unchanged, so only the neighbors
      // of vt (including vs) are marked.
      vertex_changed[config.vt] = true;
      if (options.fit)
        for (const auto [vv, ff] : mesh.ccw_vertices(config.vs, config.fl)) vertex_changed[vv] = true;
      for (const auto [vv, ff] : mesh.ccw_vertices(config.vt, config.fl)) vertex_changed[vv] = true;
      collapse(mesh, config, _recorder.get());
      _distance_sum += result.distance_sum;
      num_collapsed++;
      num_live_faces -= config.fr >= 0 ? 2 : 1;
      num_live_vertices--;
    }
    if (verb >= 2) showdf("Sweep: %8d edges, %8d collapsed\n", edge_costs.num(), num_collapsed);
    if (num_collapsed == 0) break;
  }
  cprogress.clear();
  if (verb >= 1)
    showdf("Simplified mesh: nvertices=%d nfaces=%d (%d sweeps)\n", num_live_vertices, num_live_faces, num_sweeps);
  if (verb >= 2) showdf("Attribute weights in the last sweep: norfac=%g colfac=%g\n", context.norfac, context.colfac);
  if (maxqemdist && verb >= 1)
    showdf("Estimated rms distance: %.3g of diagonal\n", distance(_distance_sum) / _diagonal);
}

void MeshSimplifier::start_recording() {
  assertx(!_recorder && !_finalized);
  _recorder = make_unique<PmRecorder>();
  hh::start_recording(_mesh, *_recorder);
}

Array<MeshSimplifier::CollapseCost> MeshSimplifier::collapse_costs(const Options& options) const {
  Array<int> chart_num_boundary_vertices;
  if (options.min_chart_bnd_vertices) chart_num_boundary_vertices = chart_boundary_vertex_counts(_mesh);
  const EcolContext context =
      make_context(options, _diam, _area, _mesh.num_live_faces(), &chart_num_boundary_vertices);
  const Array<EdgeHandle> edges = canonical_edges(_mesh);
  Array<CollapseCost> costs(edges.num());
  parallel_for(range(edges.num()), [&](const int i) {
    const EdgeHandle e = edges[i];
    costs[i].vertices = V(_mesh.vertex(e.f, mod3(e.j + 1)), _mesh.vertex(e.f, mod3(e.j + 2)));
    costs[i].cost = evaluate_ecol(_mesh, e, options, context).cost;
  });
  return costs;
}

Array<int> MeshSimplifier::pm_original_labels() const { return hh::pm_original_labels(_mesh, _recorder.get()); }

void MeshSimplifier::finalize_pm() {
  assertx(_recorder && !_finalized);
  hh::finalize_pm(_mesh, *_recorder, _base_mesh, _pminfo);
  _finalized = true;
}

void MeshSimplifier::write_pm(std::ostream& os) const {
  assertx(_finalized);
  hh::write_pm(os, _base_mesh, _pminfo, *_recorder);
}

void MeshSimplifier::make_pmesh(PMesh& pmesh) const {
  assertx(_finalized);
  hh::make_pmesh(_base_mesh, _pminfo, *_recorder, pmesh);
}

}  // namespace hh
