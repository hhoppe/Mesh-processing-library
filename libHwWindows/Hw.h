// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHWWINDOWS_HW_H_
#define MESH_PROCESSING_LIBHWWINDOWS_HW_H_

// #define WIN32_LEAN_AND_MEAN  // Not possible.
#undef NOGDI
#define Polygon Win32_Polygon  // Avoid name collision on symbol Polygon.
#include <Windows.h>           // Required by OpenGL.
#undef Polygon
#undef small  // <windows.h> defines 'small':  "#define small char" in ./shared/rpcndr.h

#include <mmsystem.h>  // timeGetDevCaps(), MMRESULT

extern "C" {
#include <GL/gl.h>  // glBegin() etc. for users of this class
}

#include "HwBase.h"

namespace hh {

// Win32 implementation of abstract windowing interface.
class Hw : public HwBase {
 public:
  Hw() = default;

  // Call anytime after init() before open():
  void set_double_buffering(bool newstate) override;
  void open() override;

  // Call anytime after init():
  void set_window_title(string s) override;
  void beep() override;

  // Call after open():
  bool suggests_stop() override;
  std::optional<Vec2<int>> get_pointer() override;
  bool get_key_modifier(EModifier modifier) override;
  void set_color_to_foreground() override;
  void set_color(const Pixel& pixel) override;
  void fill_polygon(CArrayView<Vec2<float>> points) override;
  Vec2<int> get_max_window_dims() override;
  void resize_window(const Vec2<int>& yx) override;
  bool is_fullscreen() override;
  void make_fullscreen(bool b) override;
  void grab_focus() override;

  // Call within draw_window():
  void clear_window() override;
  void hard_flush() override;

  // Call outside draw_window():
  Array<string> query_open_filenames(const string& hint_filename) override;
  bool lacks_stdin() const override;
  string query_save_filename(const string& hint_filename, bool force) override;
  void begin_draw_visible() override;
  void end_draw_visible() override;
  void wake_up() override;

  // clipboard:
  bool copy_image_to_clipboard(const Image& image) override;
  std::optional<Image> copy_clipboard_to_image() override;

 private:
  MMRESULT _sk_timerID{0};
  UINT _sk_timerResolution{0};  // Max tolerable error in timer delay (mSec).
  bool _iconic{false};
  bool _maximize{false};    // Command-line desire.
  bool _fullscreen{false};  // Command-line desire.
  int _scr_bpp{24};
  int _scr_zbufbits{24};  // Was previously 16.
  int _scr_stencilbits{0};
  int _multisample{0};
  bool _extra_console_visible{false};
  HINSTANCE _hInstance;
  HWND _hwnd;
  HDC _hDC;
  HDC _hRenderDC;
  HGLRC _hRC;
  MSG _msg;                           // The current window-message.
  HBRUSH _background_brush{nullptr};  // Window-class brush, in the background color.
  bool _frame_presented{false};       // Whether a first frame has been drawn.

  bool init_aux(Array<string>& aargs) override;
  void start_hwkey() override;
  void end_hwkey() override;
  void flush_seg() override;
  void flush_point() override;
  bool loop() override;
  void draw_text_internal(const Vec2<int>& yx, const string& s) override;
  bool system_theme_is_dark() override;

  bool got_event();  // Get an event; returns whether an event is ready.
  void handle_events();
  void handle_event();
  void handle_key(int why_called, WPARAM key_data);
  void draw_it();

  void ogl_create_window(const Vec2<int>& yx);
  void update_background_brush();
  void set_pixel_format(bool fake_first);
  LRESULT wndProc(UINT iMsg, WPARAM wParam, LPARAM lParam);
  void set_keyintr() { _is_keyintr = true; }
  friend void CALLBACK callbackSimuKey(UINT id, UINT, DWORD_PTR userData, DWORD_PTR, DWORD_PTR);
  friend LRESULT CALLBACK wndProc_wrapper(HWND hWnd, UINT iMsg, WPARAM wParam, LPARAM lParam);
};

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHWWINDOWS_HW_H_
