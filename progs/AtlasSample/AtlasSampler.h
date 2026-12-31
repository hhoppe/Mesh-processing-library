// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#ifndef MESH_PROCESSING_ATLASSAMPLE_ATLASSAMPLER_H_
#define MESH_PROCESSING_ATLASSAMPLE_ATLASSAMPLER_H_

#include <functional>  // std::function

#include "libHh/Array.h"
#include "libHh/Filter.h"
#include "libHh/Geometry.h"
#include "libHh/Image.h"
#include "libHh/Matrix.h"

namespace hh {

// Sampling of a signal defined over a texture-parameterized triangle mesh into a texture image, by rasterizing the
// faces in texture space, as in texture-mapped rendering with "clamp to edge" (texel centers at (i + .5) / size).
//
// The rasterization evaluates exact edge functions on fixed-point texture coordinates and resolves sample points
// on edges or vertices with the "top-left" rule of graphics hardware.  Therefore, each sample point (the center of
// a texel, or of a subtexel when supersampling) that lies within a set of faces with shared corner uvs and
// positive uv areas is covered by exactly one face; this lets the faces write their samples in parallel without
// synchronization.
//
// A texel is "needed" if it contributes to the bilinear reconstruction of the texture over some face, i.e., if the
// open square of half-width one texel about its center intersects the face.  Each needed texel takes the signal at
// its center, or, if its center lies outside the faces, at the closest point of its nearest face.  When
// supersampling, the samples are instead processed in horizontal bands, each with the faces that overlap it, so
// that the signal is filtered down to the texture resolution without ever storing it entirely; a texel takes the
// filtered value if all the samples weighed by the filter are covered, and is otherwise point-sampled as above, so
// that no value from outside the faces enters the filter.  The texels that are not needed (e.g., in the gutters
// between charts) take the color of a nearest needed texel, so that mipmap filtering does not mix in a background
// color, unless fill_gutters is false, in which case they are transparent black.
class AtlasSampler {
 public:
  struct Options {
    int texture_size{0};          // Resolution of the square texture image (required).
    int supersample{2};           // Sample a (texture_size * supersample)^2 grid; 1 for point sampling at the texels.
    string filter{"projection"};  // Filter for downscaling the supersampled signal; see (1).
    bool unit_normals{false};     // The signal encodes unit vectors v as v * .5 + .5; renormalize after filtering.
    string sphere_domain;         // Spherical domain {tetra, octa, octaflat, cube} of the image, or none; see (2).
    bool feather_texture{true};   // Blend the texels across the discontinuities of the image of the sphere_domain.
    bool fill_gutters{true};      // Fill the texels that are not needed; else leave them transparent black.
    // (1) The filter "projection" is the least-squares fit, which minimizes the signal approximation error;
    //     another choice is "cubic".  It is unused if supersample is 1.
    // (2) The sphere_domain applies if the uvs map the faces onto the image of a spherical domain, as in
    //     "SphereSample".
  };

  // The signal at a point of a face, given its barycentric coordinates; each channel is nominally in [0, 1].
  using FaceSignal = std::function<Vec3<float>(int f, const Bary& bary)>;

  // The `face_uvs` give the texture coordinates of the three corners of each face, and must outlive the sampler.
  // Faces with a nonpositive uv area are ignored.
  AtlasSampler(CArrayView<Vec3<Uv>> face_uvs, Options options);

  // Returns a texture image of the signal (each channel clamped to [0, 1], with alpha 255).
  [[nodiscard]] Image sample(const FaceSignal& signal) const;

 private:
  // Assigns the downscaled supersampled signal to each texel whose filter support is entirely covered by the
  // faces.  If gram is not empty, also accumulates in gram and rhs (initially zero) the normal equations of the
  // least-squares fit of the bilinear reconstruction to the covered samples.
  void sample_supersampled(const FaceSignal& signal, const Filter& filter, MatrixView<Vec3<float>> result,
                           MatrixView<uint8_t> has_value, MatrixView<Vec<float, 6>> gram,
                           MatrixView<Vec3<float>> rhs) const;

  CArrayView<Vec3<Uv>> _face_uvs;
  Options _options;
};

// An estimate of the signal approximation error, with the half-width of its approximate 95% confidence interval.
struct SignalApproximationError {
  double rms;
  double two_sigma;
};

// Returns the signal approximation error (SAE) of a texture image [Sander et al. 2002, Section 5], i.e., the
// root-mean-square difference over the surface between the signal and its bilinear reconstruction from the
// texture, estimated at random points distributed uniformly by surface area (given by `face_areas`).  The
// differences are measured in the units of the texture colors.  The two_sigma uncertainty treats the samples as
// independent; it overestimates that of the systematic sampling, and the difference between the errors of two
// textures (evaluated at the same points) is much more precise than either error.
[[nodiscard]] SignalApproximationError compute_signal_approximation_error(CArrayView<Vec3<Uv>> face_uvs,
                                                                          CArrayView<float> face_areas,
                                                                          const Image& image,
                                                                          const AtlasSampler::FaceSignal& signal,
                                                                          int num_samples = 1'000'000);

}  // namespace hh

#endif  // MESH_PROCESSING_ATLASSAMPLE_ATLASSAMPLER_H_
