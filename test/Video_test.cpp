// -*- C++ -*-  Copyright (c) Hugues Hoppe; see LICENSE.
#include "libHh/Video.h"

#include "libHh/Audio.h"  // ffmpeg_command_exists()
#include "libHh/ConsoleProgress.h"
#include "libHh/FileIO.h"
#include "libHh/Random.h"
#include "libHh/RangeOp.h"
#include "libHh/Timer.h"
using namespace hh;

namespace {

Video random_video(const Vec3<int>& dims, const string& suffix) {
  Random random(1);
  Video video(dims);
  for (Pixel& pixel : video) pixel = Pixel::gray(uint8_t(random.get_uint64() % 256));
  video.attrib().suffix = suffix;
  video.attrib().framerate = 24.;
  video.attrib().bitrate = 1'000'000;
  return video;
}

// Return the message of the exception thrown by func(), or "" if there is none.
string exception_message(auto func) {
  try {
    func();
  } catch (const std::runtime_error& ex) {
    return ex.what();
  }
  return "";
}

void test_resize() {
  Video video = random_video(V(3, 6, 10), "mp4");
  // Scaled dimensions are rounded up to even integers, except for *.avi.
  assertx(scaled_dims(video, twice(.5f)) == V(4, 6));
  const Video video2 = resize_slices(video, V(3, 5), {.filter = "box"});  // Explicit dimensions are not rounded.
  assertx(video2.dims() == V(3, 3, 5));
  assertx(video2.attrib().framerate == 24. && video2.attrib().suffix == "mp4");
  video.attrib().suffix = "avi";
  assertx(scaled_dims(video, twice(.5f)) == V(3, 5));

  VideoNv12 video_nv12(video.dims());
  convert_Video_to_VideoNv12(video, video_nv12);
  assertx(scaled_dims(video_nv12, twice(.5f)) == V(4, 6));
  const VideoNv12 same = resize_slices(video_nv12, V(6, 10));
  assertx(ranges::equal(same.get_Y(), video_nv12.get_Y()) && ranges::equal(same.get_UV(), video_nv12.get_UV()));
  // Resizing all the frames together is the same as resizing them individually.
  const VideoNv12 resized = resize_slices(video_nv12, V(4, 6));
  assertx(resized.get_Y().dims() == V(3, 4, 6));
  for_int(f, 3) {
    Nv12 frame(V(4, 6));
    resize_to(video_nv12[f], {}, nullptr, frame);
    assertx(ranges::equal(frame.get_Y(), resized.get_Y()[f]) && ranges::equal(frame.get_UV(), resized.get_UV()[f]));
  }
}

void test_write_failure() {
  // Odd dimensions are rejected, before creating any file.
  for (const string suffix : {"mp4", "mov", "mkv"}) {
    const string filename = "Video_test.odd." + suffix;
    for (const Vec2<int> sdims : {V(48, 65), V(49, 64)}) {
      const Video video = random_video(concat(V(2), sdims), suffix);
      const string message = exception_message([&] { video.write_file(filename); });
      assertx(message.contains("requires even dimensions"));
      assertx(!file_exists(filename));
    }
  }
  // An unrecognized format is an error, whether writing a few small frames or more than the capacity of a pipe.
  for (const Vec3<int>& dims : {V(2, 48, 64), V(20, 480, 640)}) {
    const Video video = random_video(dims, "unknown");
    const string filename = "Video_test.unknown";
    assertx(exception_message([&] { video.write_file(filename); }) != "");
    if (file_exists(filename)) assertx(remove_file(filename));
  }
}

void test_write_and_read() {
  if (!ffmpeg_command_exists()) return;  // (So the output of this test does not depend on it.)
  my_setenv("VIDEO_IMPLEMENTATION", "ffmpeg");
  const string filename = "Video_test.avi";
  const Video video = random_video(V(5, 25, 33), "avi");  // Nearly lossless, and supporting odd dimensions.
  video.write_file(filename);
  Video video2;
  video2.read_file(filename);
  assertx(video2.dims() == video.dims() && video2.attrib().framerate == 24.);
  for (const size_t i : range(video.size())) assertx(rgb_dist2(video.flat(i), video2.flat(i)) <= 3 * square(3));
  assertx(remove_file(filename));
}

}  // namespace

int main() {
  Timer::set_show_times(-1);
  ConsoleProgress::set_all_silent(true);
  test_resize();
  test_write_failure();
  test_write_and_read();
  showf("Done\n");
}
