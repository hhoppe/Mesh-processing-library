# libHwWindows

The Win32 implementation of the windowing class `Hw`, which the viewers `G3dOGL`, `G3dVec`, and `VideoViewer`
use to create a window, receive mouse and keyboard events, and render using OpenGL.
Its base class `HwBase` (declared in `HwBase.h` here) is shared with the X11 implementation in
[`libHwX`](../libHwX).
The Visual Studio build and the `win`, `clang`, and `mingw` configurations of `make` link this library.
The icon of a window is the one that the program embeds using a resource script, such as
[`G3dOGL.rc`](../progs/G3dOGL/G3dOGL.rc) (the script `.github/scripts/create_icons.py` creates these icons).
