// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/Video.h"

#include "libHh/Resample.h"  // resize_slices_to()
#include "libHh/StringOp.h"  // get_path_extension(), to_lower()

namespace hh {

void Video::init(const Vec3<int>& dims) {
  base::init(dims);
  if (0) {
    // Required for Nv12/YUV support, but VideoViewer uses Video as a container for arbitrary images.
    assertx(xsize() % 2 == 0 && ysize() % 2 == 0);
  }
}

void swap(Video& l, Video& r) noexcept {
  ranges::swap(implicit_cast<Video::base&>(l), implicit_cast<Video::base&>(r));
  ranges::swap(l._attrib, r._attrib);
}

void swap(VideoNv12& l, VideoNv12& r) noexcept {
  ranges::swap(l._grid_Y, r._grid_Y);
  ranges::swap(l._grid_UV, r._grid_UV);
}

string Video::diagnostic_string(const Vec3<int>& dims, const Attrib& attrib) {
  string s = sform("nframes~%d %dx%d (%gfps)", dims[0], dims[2], dims[1], attrib.framerate);
  if (attrib.suffix != "") s += " (" + attrib.suffix + ")";
  const int brate = attrib.bitrate;
  if (brate)
    s += (brate > 1'000'000 ? sform(" (%.2f Mbps)", brate / 1'000'000.f)
          : brate > 1000    ? sform(" (%.2f kbps)", brate / 1000.f)
                            : sform(" (%d bps)", brate));
  return s;
}

//----------------------------------------------------------------------------

bool filename_is_video(const string& filename) {
  static constexpr auto k_extensions = to_Vec<std::string_view>({
      "mpg", "mpeg", "mpe",  "mpv", "mp2", "mpeg2", "mp4", "mpeg4", "mov", "avi", "wmv", "flv",
      "m2v", "m4v",  "webm", "ogv", "3gp", "mts",   "gif", "vob",   "qt",  "asf", "3g2", "mkv",
  });
  return contains(k_extensions, to_lower(get_path_extension(filename)));
}

std::string_view video_suffix_for_magic_byte(uchar c) {
  // See also image_suffix_for_magic_byte() and audio_suffix_for_magic_byte().
  // Documentation on prefixes for various video containers:
  //  *.mp4: "\000\000\000\030ftypmp42", "\000\000\000 ftypisom", "\000\000\000\034ftypisom"
  //  *.wmv: "0&\262u"
  //  *.avi: "RIFF"
  //  *.mov: "\000\000\000\030ftypqt   \a\t\000"
  //  *.webm: \0x1a\0x45\0xdf\0xa3
  // See https://en.wikipedia.org/wiki/List_of_file_signatures
  switch (c) {
    case 0: return "mp4";  // u'\x00'; or "mov".
    case '0': return "wmv";
    case 'R': return "avi";
    case 'G': return "gif";
    case '\x1a': return "webm";
    default: return "";
  }
}

//----------------------------------------------------------------------------

void convert_VideoNv12_to_Video(CVideoNv12View vnv12, GridView<3, Pixel> video) {
  assertx(vnv12.nframes() == video.dim(0));
  parallel_for(range(video.dim(0)), [&](const int f) { convert_Nv12_to_Image(vnv12[f], video[f]); });
}

void convert_Video_to_VideoNv12(CGridView<3, Pixel> video, VideoNv12View vnv12) {
  assertx(vnv12.nframes() == video.dim(0));
  parallel_for(range(video.dim(0)), [&](const int f) { convert_Image_to_Nv12(video[f], vnv12[f]); });
}

//----------------------------------------------------------------------------

Video resize_slices(const Video& video, const Vec2<int>& sdims, const ResizeOptions<2>& options, const Pixel* cval) {
  Video newvideo(video.nframes(), sdims);
  newvideo.attrib() = video.attrib();
  if (product(sdims))
    resize_slices_to(video, options, cval, newvideo);
  else
    Warning("resizing to empty frames");
  return newvideo;
}

VideoNv12 resize_slices(const VideoNv12& video_nv12, const Vec2<int>& sdims, const ResizeOptions<2>& options,
                        const Pixel* cval) {
  VideoNv12 newvideo_nv12(concat(V(video_nv12.nframes()), sdims));  // (Asserts that sdims are even.)
  if (product(sdims)) {
    // As in resize_to(CNv12View, ...), but resizing all the frames of each plane together.
    const uint8_t cval_Y = cval ? Y_from_RGB(*cval) : uint8_t{0};
    const Vec2<uint8_t> cval_UV = cval ? V(U_from_RGB(*cval), V_from_RGB(*cval)) : twice(uint8_t{0});
    resize_slices_to(video_nv12.get_Y(), options, cval ? &cval_Y : nullptr, newvideo_nv12.get_Y());
    ResizeOptions<2> options_UV = options;
    options_UV.gamma = "identity";  // The chroma planes are not gamma-encoded intensities.
    resize_slices_to(video_nv12.get_UV(), options_UV, cval ? &cval_UV : nullptr, newvideo_nv12.get_UV());
  } else {
    Warning("resizing to empty frames");
  }
  return newvideo_nv12;
}

namespace {

Vec2<int> scaled_spatial_dims(const Vec2<int>& sdims, const Vec2<float>& syx, bool round_to_even) {
  assertx(min(syx) >= 0.f);
  const Vec2<int> newdims = convert<int>(convert<float>(sdims) * syx + .5f);
  return round_to_even ? (newdims + 1) / 2 * 2 : newdims;
}

}  // namespace

Vec2<int> scaled_dims(const Video& video, const Vec2<float>& syx) {
  return scaled_spatial_dims(video.spatial_dims(), syx, video.attrib().suffix != "avi");
}

Vec2<int> scaled_dims(const VideoNv12& video_nv12, const Vec2<float>& syx) {
  return scaled_spatial_dims(video_nv12.get_Y().dims().tail<2>(), syx, true);
}

}  // namespace hh
