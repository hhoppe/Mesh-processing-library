// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/FileIO.h"

#include <fcntl.h>     // O_NOINHERIT, O_BINARY
#include <sys/stat.h>  // struct stat, stat(), struct _stati64, _wstati64()
#include <version>

#if defined(_WIN32)

#define WIN32_LEAN_AND_MEAN
#include <Windows.h>              // SetStdHandle(), STD_INPUT_HANDLE, FindFirstFile(), FindNextFile()
#include <io.h>                   // _pipe(), dup(), close(), etc.
#include <process.h>              // getpid(), _wspawnvp(), cwait()   (wspawnvp() has bad signature, at least in mingw)
#include <shellapi.h>             // SHFileOperation(), SHFILEOPSTRUCTW
#include <sys/utime.h>            // struct utimbuf, struct _utimbuf, utime(), _wutime()
#include <urlmon.h>               // URLDownloadToCacheFile()
HH_REFERENCE_LIB("shell32.lib");  // SHFileOperation()
HH_REFERENCE_LIB("urlmon.lib");   // URLDownloadToCacheFile()
// #define USE_IFILEOPERATION 1  // Else use older SHFileOperation().
#if defined(USE_IFILEOPERATION)
#include <shobjidl.h>           // IFileOperation: SHCreateItemFromParsingName, etc.
HH_REFERENCE_LIB("ole32.lib");  // IFileOperation.
#endif

#else

#include <dirent.h>    // struct dirent, opendir(), readdir(), closedir()
#include <sys/wait.h>  // wait(), waidpid()
#include <unistd.h>    // unlink(), getpid(), execvp(), etc.
#include <utime.h>     // struct utimbuf, struct _utimbuf, utime()

#endif  // defined(_WIN32)

#if defined(IO_USE_FSTREAM) || defined(IO_USE_STDIO_FILEBUF) || defined(IO_USE_CFSTREAM)
// Use specified setting.
#elif 0  // Use to force for testing.
#define IO_USE_CFSTREAM
#elif defined(_MSVC_STL_VERSION)
#define IO_USE_FSTREAM
#elif defined(__GLIBCXX__)
#define IO_USE_STDIO_FILEBUF
#else
#define IO_USE_CFSTREAM
#endif

#if defined(IO_USE_STDIO_FILEBUF)
#include <ext/stdio_filebuf.h>  // __gnu_cxx::stdio_filebuf<char>
#endif

#include <atomic>
#include <cctype>   // isalnum()
#include <cstring>  // memmove()
#include <exception>
#include <fstream>  // ifstream, ofstream
#include <mutex>    // mutex, scoped_lock

#include "libHh/StringOp.h"
#include "libHh/Vec.h"

// Note that RFile/WFile first construct a FILE* (which is accessible via cfile()), then a std::stream on top.
// This is quite flexible.  Used in:
// - Image_libs.cpp so that libpng and libjpeg can work directly on FILE*; this could easily be worked around
//    because these libraries support user-defined reader/writer functions, which could access std::stream.
// - G3dio.cpp to create a RBuffer directly on the POSIX file descriptor fileno(cfile());
//   It might be possible to implement RBuffer as a custom adaptively resizable std::streambuf
//   but we would still require access to the POSIX fd to do non-blocking IO.

namespace hh {

namespace {

std::mutex s_mutex;  // For all popen(), pclose() operations in this file.

FILE* my_popen(const string& command, const string& mode);
FILE* my_popen(CArrayView<string> sargv, const string& mode);
int my_pclose(FILE* file);

inline bool character_requires_quoting(char ch) {
  // The `cmd` special characters include: space, "&()[]{}^=;!'+,`~".
  return !std::isalnum(static_cast<unsigned char>(ch)) &&
         !std::string_view(":/-@_.").contains(ch);  // Removed "+" and ",".
}

bool string_requires_quoting(const string& s) { return ranges::any_of(s, character_requires_quoting); }

string portable_simple_quote(const string& s) { return string_requires_quoting(s) ? '"' + s + '"' : s; }

// ***

#if defined(IO_USE_CFSTREAM)

// Open fstream on (C stdio) FILE* or POSIX fd:
// https://stackoverflow.com/questions/2746168/how-to-construct-a-c-fstream-from-a-posix-file-descriptor

// Related: https://stackoverflow.com/questions/10667543/creating-fstream-object-from-a-file-pointer

// Related: https://stackoverflow.com/questions/14734091/how-to-open-custom-i-o-streams-from-within-a-c-program
//  solutions by Andy Prowl (unbuffered), James Kanze (buffered)

// Related: https://stackoverflow.com/questions/4151504/wrapping-file-with-custom-stdostream

// https://www.josuttis.com/cppcode/fdstream.hpp   -- see ~/git/hh_src/_other/fdstream.h

// Also http://ilab.usc.edu/rjpeters/groovx/stdiobuf_8cc-source.html and
//      http://ilab.usc.edu/rjpeters/groovx/stdiobuf_8h-source.html

int seekdir_to_origin(std::ios_base::seekdir dir) {
  switch (dir) {
    case std::ios_base::beg: return SEEK_SET;
    case std::ios_base::end: return SEEK_END;
    case std::ios_base::cur: return SEEK_CUR;
    default: assertnever("");
  }
}

// An implementation of streambuf that reads from a (C stdio) FILE* input stream using a small buffer.
// Limitations: the FILE* cannot be simultaneously used for writing; the input data is buffered twice!
class icfstreambuf : public std::streambuf {
 public:
  icfstreambuf(FILE* file) : _file(file), _buffer0(buffer + putback_size) {
    setg(_buffer0, _buffer0, _buffer0);  // Set empty: eback() == beg, gptr() == cur, egptr() == end are all the same.
  }

 protected:
  // Note that default streambuf::showmanyc() returns 0 to indicate we don't know how many characters are available.
  virtual int_type underflow() override {  // Add some characters to the buffer if empty.
    if (gptr() < egptr()) return traits_type::to_int_type(*gptr());
    // Copy up to putback_size previously read characters into putback buffer.
    int putback_num = 0;
    if (1) {
      putback_num = min(int(gptr() - eback()), putback_size);
      ASSERTX(putback_num >= 0 && putback_num <= putback_size);
      std::memmove(_buffer0 - putback_num, gptr() - putback_num, putback_num);  // Ranges may overlap.
    }
    size_t num = fread(_buffer0, sizeof(char), buffer_size, _file);
    if (num <= 0) {
      if (ferror(_file)) throw std::runtime_error("Error reading file");  // The istream catches it and sets badbit.
      return traits_type::eof();  // Or `EOF`.  On failure we retain gptr() == egptr().
    }
    setg(_buffer0 - putback_num, _buffer0, _buffer0 + num);
    return traits_type::to_int_type(*gptr());
  }
  virtual pos_type seekoff(off_type off, std::ios_base::seekdir dir, std::ios_base::openmode which) override {
    Warning("untested");
    assertx(!(which & std::ios_base::out));
    if (!(which & std::ios_base::in)) return std::streampos(std::streamoff(-1));
    if (fseek(_file, assert_narrow_cast<long>(off), seekdir_to_origin(dir)) != 0)
      return std::streampos(std::streamoff(-1));
    // Don't clear buffer if called from tellg().
    if (!(dir == std::ios_base::cur && off == 0)) setg(_buffer0, _buffer0, _buffer0);
    return ftell(_file);
  }
  virtual pos_type seekpos(pos_type pos, std::ios_base::openmode which) override {
    Warning("untested");
    assertx(!(which & std::ios_base::out));
    if (!(which & std::ios_base::in)) return std::streampos(std::streamoff(-1));
    if (fseek(_file, assert_narrow_cast<long>(pos), SEEK_SET) != 0) return std::streampos(std::streamoff(-1));
    setg(_buffer0, _buffer0, _buffer0);
    return ftell(_file);
  }

 private:
  FILE* _file;
  static constexpr int putback_size = 4;
  static constexpr int buffer_size = 4096;
  char buffer[putback_size + buffer_size];
  char* const _buffer0;
};

// Create a std::fstream wrapper around a (C stdio) FILE* input stream (which is not closed upon destruction).
class icfstream : public std::istream {
 public:
  icfstream(FILE* file) : std::istream(nullptr), _buf(file) { rdbuf(&_buf); }

 private:
  icfstreambuf _buf;
};

// An implementation of streambuf that writes to a (C stdio) FILE* output stream.
// Limitations: the FILE* cannot be simultaneously used for reading.
class ocfstreambuf : public std::streambuf {
 public:
  ocfstreambuf(FILE* file) : _file(file) {}

 protected:
  virtual int_type overflow(int_type ch) override {  // Write one character.
    // setp() would set pbase() == beg, pptr() == cur, epptr() == end.
    return ch == traits_type::eof() ? ch : fputc(ch, _file);  // Or `EOF`.
  }
  virtual std::streamsize xsputn(const char* s, std::streamsize count) override {  // Write multiple characters.
    return fwrite(s, sizeof(char), assert_narrow_cast<size_t>(count), _file);
  }
  virtual pos_type seekoff(off_type off, std::ios_base::seekdir dir, std::ios_base::openmode which) override {
    Warning("untested");
    assertx(!(which & std::ios_base::in));
    if (!(which & std::ios_base::out)) return std::streampos(std::streamoff(-1));
    if (fseek(_file, assert_narrow_cast<long>(off), seekdir_to_origin(dir)) != 0)
      return std::streampos(std::streamoff(-1));
    return ftell(_file);
  }
  virtual pos_type seekpos(pos_type pos, std::ios_base::openmode which) override {
    Warning("untested");
    assertx(!(which & std::ios_base::in));
    if (!(which & std::ios_base::out)) return std::streampos(std::streamoff(-1));
    if (fseek(_file, assert_narrow_cast<long>(pos), SEEK_SET) != 0) return std::streampos(std::streamoff(-1));
    return ftell(_file);
  }
  virtual int sync() override { return fflush(_file); }

 private:
  FILE* _file;
};

// Create a std::fstream wrapper around a (C stdio) FILE* output stream (which is not closed upon destruction).
class ocfstream : public std::ostream {
 public:
  ocfstream(FILE* file) : std::ostream(nullptr), _buf(file) { rdbuf(&_buf); }

 private:
  ocfstreambuf _buf;
};

#endif  // defined(IO_USE_CFSTREAM)

}  // namespace

// *** RFile::Implementation and WFile::Implementation

namespace {

// The size of the I/O buffers: much larger than the defaults (4 KiB for a FILE, 8 KiB for a stdio_filebuf), it
// reduces the number of read() and write() calls, which are slow on some file systems.  (Reading 92 MB of
// progressive meshes from /mnt/c in WSL took 1.7 s with 8 KiB, 0.86 s with 64 KiB, and 0.71 s with 256 KiB or
// more.)
constexpr size_t k_buffer_size = 256 * 1024;

// Give the larger buffer to a FILE, before any I/O on it.
[[maybe_unused]] FILE* with_large_buffer(FILE* file) {
  setvbuf(file, nullptr, _IOFBF, k_buffer_size);
  return file;
}

}  // namespace

#if defined(IO_USE_FSTREAM)

class RFile::Implementation {
 public:
  explicit Implementation(FILE* file) : _ifstream(with_large_buffer(file)) {}  // Non-standard MSVC extension.
  std::istream* get_stream() { return &_ifstream; }
  [[nodiscard]] bool read_failed() const { return false; }  // (An error is instead reported by ferror().)

 private:
  std::ifstream _ifstream;
};

class WFile::Implementation {
 public:
  explicit Implementation(FILE* file) : _ofstream(with_large_buffer(file)) {}  // Non-standard MSVC extension.
  std::ostream* get_stream() { return &_ofstream; }

 private:
  std::ofstream _ofstream;
};

#elif defined(IO_USE_STDIO_FILEBUF)

class RFile::Implementation {
 public:
  Implementation(FILE* file) : _filebuf(file, std::ios_base::in, k_buffer_size), _istream(&_filebuf) {}
  std::istream* get_stream() { return &_istream; }
  [[nodiscard]] bool read_failed() const { return _filebuf.read_failed(); }

 private:
  // Record any read error, which stdio_filebuf throws.  The istream catches it and sets badbit, unless the buffer
  // is read directly, as in `os << is.rdbuf()`.  (It bypasses the FILE, so ferror() does not report the error.)
  class CheckedFilebuf : public __gnu_cxx::stdio_filebuf<char> {  // This is gcc-specific.
    bool _read_failed{false};
    template <typename Func> auto record_failure(const Func& func) {
      try {
        return func();
      } catch (...) {
        _read_failed = true;
        throw;
      }
    }

   public:
    using __gnu_cxx::stdio_filebuf<char>::stdio_filebuf;
    [[nodiscard]] bool read_failed() const { return _read_failed; }

   protected:
    int_type underflow() override {
      return record_failure([&] { return __gnu_cxx::stdio_filebuf<char>::underflow(); });
    }
    std::streamsize xsgetn(char* s, std::streamsize n) override {
      return record_failure([&] { return __gnu_cxx::stdio_filebuf<char>::xsgetn(s, n); });
    }
  };
  CheckedFilebuf _filebuf;
  std::istream _istream;
};

class WFile::Implementation {
 public:
  Implementation(FILE* file) : _filebuf(file, std::ios_base::out, k_buffer_size), _ostream(&_filebuf) {}
  std::ostream* get_stream() { return &_ostream; }

 private:
  __gnu_cxx::stdio_filebuf<char> _filebuf;  // This is gcc-specific.
  std::ostream _ostream;
};

#elif defined(IO_USE_CFSTREAM)

class RFile::Implementation {
 public:
  Implementation(FILE* file) : _icfstream(with_large_buffer(file)) {}
  std::istream* get_stream() { return &_icfstream; }
  [[nodiscard]] bool read_failed() const { return false; }  // (An error is instead reported by ferror().)

 private:
  icfstream _icfstream;  // Cross-platform but less efficient due to extra buffering.
};

class WFile::Implementation {
 public:
  Implementation(FILE* file) : _ocfstream(with_large_buffer(file)) {}
  std::ostream* get_stream() { return &_ocfstream; }

 private:
  ocfstream _ocfstream;  // Cross-platform but slightly less efficient due to extra API layer.
};

#else
#error
#endif

// *** RFile

namespace {

// Return the exit code of a command given the status returned by my_pclose(), or -1 if it did not exit normally.
int exit_code_of_status(int status) {
#if defined(_WIN32)
  return status;
#else
  return status != -1 && WIFEXITED(status) ? WEXITSTATUS(status) : -1;
#endif
}

}  // namespace

RFile::RFile(string filename) {
  std::scoped_lock lock(s_mutex);  // For popen(), and just to be safe, for fopen() as well.
  _filename = filename;
  filename = get_canonical_path(filename);
  const string mode = "r";
  if (is_url(_filename)) {
#if defined(_WIN32) && !defined(__MINGW32__)
    // Download the complete content, as streaming (e.g. using fmemopen()) is unavailable on Windows.
    // Retry after a failure, as wget does below, so that a transient network error is not fatal.
    WCHAR cache_filename[MAX_PATH];
    const int max_attempts = 3;
    for (int attempt = 1;; attempt++) {
      const HRESULT hr =
          URLDownloadToCacheFileW(nullptr, utf16_from_utf8(_filename).c_str(), cache_filename, MAX_PATH, 0, nullptr);
      if (SUCCEEDED(hr)) break;
      if (attempt == max_attempts) {
        const bool network_failure =
            hr == INET_E_RESOURCE_NOT_FOUND || hr == INET_E_CANNOT_CONNECT || hr == INET_E_CONNECTION_TIMEOUT;
        throw std::runtime_error(sform("%s '%s' (HRESULT 0x%08lX)",
                                       network_failure ? "Network failure downloading" : "Failed to download",
                                       _filename.c_str(), static_cast<unsigned long>(hr)));
      }
      my_sleep(1.);
    }
    _file = _wfopen(cache_filename, L"rb");
#else
    // Stream the content; a failure of wget (exit status 4 for a network failure) is detected when closing.
    // By default, wget does not retry after an HTTP error; those listed here are often transient.
    _file_ispipe = true;
    _check_command = true;
    _file = my_popen(
        V<string>("wget", "--quiet", "--tries=3", "--waitretry=5", "--retry-connrefused", "--retry-on-host-error",
                  "--retry-on-http-error=429,500,502,503,504", "--output-document=-", _filename),
        mode);
#endif
  } else if (filename.ends_with('|')) {
    _file_ispipe = true;
    _file = my_popen(_filename.substr(0, _filename.find_last_not_of(" |") + 1), mode);  // No quoting at all.
  } else if (filename.ends_with(".gz") || filename.ends_with(".Z")) {
    _file_ispipe = true;
    _check_command = true;
    _file = my_popen(V<string>("gzip", "-d", "-c", filename), mode);  // Gzip supports .Z (replacement for zcat).
  } else if (filename == "-") {
    // assertw(!HH_POSIX(isatty)(0));
    _file_isstd = true;
    _file = stdin;
    _is = &std::cin;
  } else if (file_exists(filename)) {
    if (!assertw(!file_exists(filename + ".Z")) || !assertw(!file_exists(filename + ".gz")))
      showdf("** Using uncompressed version of '%s'\n", filename.c_str());
#if defined(_WIN32)
    _file = _wfopen(utf16_from_utf8(filename).c_str(), L"rb");
#else
    _file = fopen(filename.c_str(), "rb");
#endif
  } else if (file_exists(filename + ".gz") || file_exists(filename + ".Z")) {
    const string compressed_filename = filename + (file_exists(filename + ".gz") ? ".gz" : ".Z");
    _file_ispipe = true;
    _check_command = true;
    _file = my_popen(V<string>("gzip", "-d", "-c", compressed_filename), mode);
  }
  if (_file && !_is) {
    _impl = make_unique<Implementation>(_file);
    _is = _impl->get_stream();
  }
  if (!_is) throw std::runtime_error("Could not open file '" + _filename + "' for reading");
}

RFile::~RFile() {
  const string error = close_internal(_check_command);
  if (error != "" && !std::uncaught_exceptions()) assertnever(error);
}

void RFile::close() {
  const string error = close_internal(true);
  if (error != "") throw std::runtime_error(error);
}

// Close the stream.  Return a description of any read error, or, if check_command and the stream was read to the
// end of the output of a pipe command, of any failure of the command; else return "".
string RFile::close_internal(bool check_command) {
  if (!_file) return "";
  const auto read_failed = [&] { return _is->bad() || ferror(_file) || (_impl && _impl->read_failed()); };
  bool failed = read_failed();
  bool check = false;
  if (check_command && _file_ispipe) {  // (Not within the lock, as peek() may wait for the command.)
    _is->clear();                       // A failed read (e.g. of malformed content) need not be at the end.
    check = _is->peek() < 0;            // Was the output read to the end?
    failed = failed || read_failed();
  }
  std::scoped_lock lock(s_mutex);  // For pclose(), and just to be safe, for fclose() as well.
  _impl = nullptr;
  _is = nullptr;
  int exit_code = 0;
  if (_file_ispipe) {
    exit_code = exit_code_of_status(my_pclose(_file));
  } else if (!_file_isstd) {
    assertw(!fclose(_file));
  }
  _file = nullptr;
  if (failed) return "Error while reading '" + _filename + "'";
  if (!check || !exit_code) return "";
  if (is_url(_filename))
    return sform("%s '%s' (wget exit status %d)",
                 exit_code == 4 ? "Network failure downloading" : "Failed to download", _filename.c_str(), exit_code);
  if (is_pipe(_filename)) return sform("Command '%s' failed (exit status %d)", _filename.c_str(), exit_code);
  if (exit_code == 2) return "";  // Just a warning from gzip, e.g. "trailing garbage ignored".
  return sform("Failed to decompress '%s' (gzip exit status %d)", _filename.c_str(), exit_code);
}

// *** WFile

WFile::WFile(string filename) {
  std::scoped_lock lock(s_mutex);  // For popen(), and just to be safe, for fopen() as well.
  assertx(filename != "");
  const string original_filename = filename;
  _command = original_filename.substr(min(original_filename.find_first_not_of("| "), original_filename.size()));
  filename = get_canonical_path(filename);
  const string mode = "w";
  if (filename.starts_with('|')) {
    _file_ispipe = true;
    _file = my_popen(original_filename.substr(1), mode);  // No quoting at all.
  } else if (filename.ends_with(".Z")) {
    _file_ispipe = true;
    _file = my_popen(("compress >" + portable_simple_quote(filename)), mode);
  } else if (filename.ends_with(".gz")) {
    _file_ispipe = true;
    _file = my_popen(("gzip >" + portable_simple_quote(filename)), mode);
  } else if (filename == "-") {
    _file_isstd = true;
    _file = stdout;
    _os = &std::cout;
  } else {
#if defined(_WIN32)
    _file = _wfopen(utf16_from_utf8(filename).c_str(), L"wb");
#else
    _file = fopen(filename.c_str(), "wb");
#endif
  }
  if (_file && !_os) {
    _impl = make_unique<Implementation>(_file);
    _os = _impl->get_stream();
  }
  if (!(_os && *_os)) throw std::runtime_error("Could not open file '" + original_filename + "' for writing");
}

WFile::~WFile() {
  const string error = close_internal();
  if (error != "") {
    Warning("WFile failed upon closing");
    showf("%s\n", error.c_str());
  }
}

void WFile::close() {
  const string error = close_internal();
  if (error != "") throw std::runtime_error(error);
}

// Close the stream, and return a description of any failure, else "".
string WFile::close_internal() {
  if (!_file) return "";
  std::scoped_lock lock(s_mutex);  // For pclose(), and just to be safe, for fclose() as well.
  bool ok = !_os || _os->flush();
  _impl = nullptr;
  _os = nullptr;
  if (fflush(_file)) ok = false;
  int exit_code = 0;
  if (_file_ispipe) {
    exit_code = exit_code_of_status(my_pclose(_file));
  } else if (!_file_isstd && fclose(_file)) {
    ok = false;
  }
  _file = nullptr;
  if (exit_code) return sform("Command '%s' failed (exit status %d)", _command.c_str(), exit_code);
  if (!ok) return "Error writing to '" + _command + "'";
  return "";
}

// *** ReversedLinesReader

// This reader uses chunked fread() rather than a memory-mapped file.  In Oct 2026 benchmarks reading a 4 GiB file
// backward (Ryzen 9 5900X; clang++ under WSL, MSVC under Windows), the forward-sequential hint of the mapping made
// a cold read 27x slower under Linux, and any mapping without explicit prefetching was 8x slower cold under
// Windows.  Prefetching 4 MiB windows ahead of the scan won cold under Linux (3.7 s vs. 5.3 s) but lost under
// Windows (3.1 s vs. 1.8 s), and with a warm cache, mapping was 10-30% slower on both, so it would not justify the
// platform-specific code.

ReversedLinesReader::ReversedLinesReader(const string& filename) : _rfile(filename) {
  // Reject the cases in which RFile would read through a pipe (including its fallback to filename + ".gz").
  assertx(!file_requires_pipe(filename) && file_exists(filename));
  FILE* const file = _rfile.cfile();
#if defined(_WIN32)
  assertx(!_fseeki64(file, 0, SEEK_END));
  _pos = _ftelli64(file);
#else
  static_assert(sizeof(off_t) == 8);
  assertx(!fseeko(file, 0, SEEK_END));
  _pos = ftello(file);
#endif
  assertx(_pos >= 0);
  if (!_pos) {
    _done = true;
    return;
  }
  read_chunk();
  if (_buf.back() == '\n') _buf.pop_back();  // Else the last line is unterminated.
}

void ReversedLinesReader::read_chunk() {
  FILE* const file = _rfile.cfile();
  constexpr int64_t k_chunk_size = 1 << 20;  // 1 MiB.
  const int64_t chunk_size = min(_pos, k_chunk_size);
  _pos -= chunk_size;
  const size_t n = size_t(chunk_size);
#if defined(_WIN32)
  assertx(!_fseeki64(file, _pos, SEEK_SET));
#else
  assertx(!fseeko(file, off_t(_pos), SEEK_SET));
#endif
  const size_t old_size = _buf.size();
  _buf.resize(old_size + n);
  std::memmove(_buf.data() + n, _buf.data(), old_size);
  assertx(fread(_buf.data(), 1, n, file) == n);
}

bool ReversedLinesReader::getline(string& line) {
  if (_done) return false;
  for (;;) {
    if (const size_t i = _buf.rfind('\n'); i != string::npos) {
      line.assign(_buf, i + 1);
      _buf.resize(i);
      break;
    }
    if (!_pos) {
      line = _buf;
      _done = true;
      break;
    }
    read_chunk();
  }
  if (line.size() && line.back() == '\r') line.pop_back();
  return true;
}

// *** Misc

bool file_exists(const string& name) {
#if defined(_WIN32)
  struct _stati64 fstat;
  if (_wstati64(utf16_from_utf8(name).c_str(), &fstat)) return false;
#else
  struct stat fstat;
  // If this assertion failed, we might include "#define _FILE_OFFSET_BITS 64" at the top of the file.
  static_assert(sizeof(fstat.st_size) == sizeof(int64_t), "Would be unable to open files larger than 2 GB.");
  if (stat(name.c_str(), &fstat)) return false;
#endif
  if ((fstat.st_mode & S_IFMT) == S_IFDIR) {
    if (0) Warning("Found directory when expecting a file");
    if (0) SHOW("found directory '" + name + "' when expecting a file");
    return false;
  }
  return true;
}

bool directory_exists(const string& name) {
#if defined(_WIN32)
  struct _stati64 fstat;
  if (_wstati64(utf16_from_utf8(name).c_str(), &fstat)) return false;
#else
  struct stat fstat;
  if (stat(name.c_str(), &fstat)) return false;
#endif
  if ((fstat.st_mode & S_IFMT) == S_IFDIR) return true;  // Test if a directory.
  return false;
}

bool is_pipe(const string& name) { return name.starts_with('|') || name.ends_with('|'); }

bool is_url(const string& name) { return name.starts_with("https://") || name.starts_with("http://"); }

bool file_requires_pipe(const string& name) {
  return name == "-" || name.ends_with(".Z") || name.ends_with(".gz") || is_pipe(name) || is_url(name);
}

// Returns the size in bytes, or -1 on error.
int64_t get_file_size(const string& name) {
#if defined(_WIN32)
  struct _stati64 fstat;
  if (_wstati64(utf16_from_utf8(name).c_str(), &fstat)) return -1;
#else
  struct stat fstat;
  if (stat(name.c_str(), &fstat)) return -1;
#endif
  return fstat.st_size;
}

// Returns the modification time, or 0 on error.
uint64_t get_path_modification_time(const string& name) {
#if defined(_WIN32)
  // (Gives 64-bit time, unlike _wstat32i64.)
  struct _stati64 fstat;
  if (_wstati64(utf16_from_utf8(name).c_str(), &fstat)) return 0;
#else
  struct stat fstat;
  if (stat(name.c_str(), &fstat)) return 0;
#endif
  return fstat.st_mtime;
}

// Returns success.
bool set_path_modification_time(const string& name, uint64_t time) {
  // https://msdn.microsoft.com/en-us/library/4wacf567.aspx
#if defined(_WIN32)
  struct _utimbuf ut;
  ut.actime = time;
  ut.modtime = time;
  return !_wutime(utf16_from_utf8(name).c_str(), &ut);
#else
  struct utimbuf ut;
  ut.actime = time;
  ut.modtime = time;
  return !utime(name.c_str(), &ut);
#endif
}

namespace {
enum class EType { files, directories };
Array<string> get_in_directory(const string& directory, EType type) {
  // https://stackoverflow.com/questions/306533/how-do-i-get-a-list-of-files-in-a-directory-in-c
  // Also https://stackoverflow.com/questions/612097/how-can-i-get-the-list-of-files-in-a-directory-using-c-or-c
  Array<string> ar_filenames;
#if defined(_WIN32)
  WIN32_FIND_DATAW file_data;
  HANDLE dir = FindFirstFileW(utf16_from_utf8(directory + "/*").c_str(), &file_data);
  {
    if (dir == INVALID_HANDLE_VALUE) return ar_filenames;  // No files found; i.e., return {}, but named for NRVO.
    do {
      string file_name = utf8_from_utf16(file_data.cFileName);
      const bool is_directory = !!(file_data.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY);
      if ((type == EType::files && is_directory) || (type == EType::directories && !is_directory)) continue;
      if (is_directory && (file_name == "." || file_name == "..")) continue;
      ar_filenames.push(std::move(file_name));
    } while (FindNextFileW(dir, &file_data));
  }
  assertx(FindClose(dir));
#else
  DIR* dir = opendir(directory.c_str());
  assertx(dir);
  {
    while (struct dirent* ent = readdir(dir)) {
      string file_name = ent->d_name;
      const string path_name = directory + "/" + file_name;
      struct stat st;
      if (stat(path_name.c_str(), &st) == -1) continue;
      const bool is_directory = (st.st_mode & S_IFMT) == S_IFDIR;
      if ((type == EType::files && is_directory) || (type == EType::directories && !is_directory)) continue;
      if (is_directory && (file_name == "." || file_name == "..")) continue;
      ar_filenames.push(std::move(file_name));
    }
  }
  assertx(!closedir(dir));
#endif
  return ar_filenames;
}
}  // namespace

Array<string> get_files_in_directory(const string& directory) { return get_in_directory(directory, EType::files); }

Array<string> get_directories_in_directory(const string& directory) {
  return get_in_directory(directory, EType::directories);
}

bool command_exists_in_path(const string& name) {
  const string s = getenv_string("PATH");
  const char pathsep = s.contains(';') || s.contains('\\') ? ';' : ':';
  string::size_type i = 0;
  for (;;) {
    auto j = s.find_first_of(pathsep, i);  // May equal string::npos.
    const string dir = s.substr(i, j - i);
    if (file_exists(dir + '/' + name) || file_exists(dir + '/' + name + ".bat") ||
        file_exists(dir + '/' + name + ".exe"))
      return true;
    if (j == string::npos) break;
    i = j + 1;
  }
  return false;
}

bool remove_file(const string& name) {
  const int max_attempts = 10;
  for_int(i, max_attempts) {
    if (i) my_sleep(0.1);
    if (!HH_POSIX(unlink)(name.c_str())) return true;  // Success.
    if (errno != EACCES) return false;
    // Because a cloud sync service like Dropbox may hold a temporary lock on the file,
    // we wait and try again a few times.
  }
  return false;
}

bool recycle_path(const string& pathname) {
#if defined(_WIN32)
  // https://msdn.microsoft.com/en-us/library/windows/desktop/bb762164%28v=vs.85%29.aspx
  // typedef struct _SHFILEOPSTRUCT {
  //   HWND         hwnd;
  //   UINT         wFunc;
  //   PCZZTSTR     pFrom;
  //   PCZZTSTR     pTo;
  //   FILEOP_FLAGS fFlags;
  //   BOOL         fAnyOperationsAborted;
  //   LPVOID       hNameMappings;
  //   PCTSTR       lpszProgressTitle;
  // } SHFILEOPSTRUCT, *LPSHFILEOPSTRUCT;
  assertx(is_path_absolute(pathname));
  std::wstring wfilenames;
  {
    string name = pathname;
    for_int(i, narrow_cast<int>(name.size())) {
      if (name[i] == '/') name[i] = '\\';
    }
    wfilenames = utf16_from_utf8(name);
    wfilenames.push_back(0);  // For double-null termination.
  }
#if defined(USE_IFILEOPERATION)
  // Default may be COINIT_MULTITHREADED, but VT code assumes COINIT_APARTMENTTHREADED.
  HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
  assertx(SUCCEEDED(hr) || hr == S_FALSE);  // May equal S_FALSE if COM was previously initialized.
  IFileOperation* file_op{};
  assertx(SUCCEEDED(CoCreateInstance(CLSID_FileOperation, nullptr, CLSCTX_ALL, IID_PPV_ARGS(&file_op))));
  assertx(SUCCEEDED(file_op->SetOperationFlags(FOF_ALLOWUNDO | FOF_SILENT | FOF_NOCONFIRMATION | FOF_NOERRORUI |
                                               FOF_NOCONFIRMMKDIR)));
  IShellItem* item{};
  hr = SHCreateItemFromParsingName(wfilenames.c_str(), nullptr, IID_PPV_ARGS(&item));
  if (SUCCEEDED(hr)) {
    hr = file_op->DeleteItem(item, nullptr);  // To Recycle Bin.
    if (SUCCEEDED(hr)) {
      hr = file_op->PerformOperations();  // (May mysteriously hang for a few sec?  It is due to Dropbox!).
      if (!SUCCEEDED(hr) && 1) SHOW("PerformOperations failed", pathname);
    } else {
      if (1) SHOW("DeleteItem failed", pathname);
    }
    item->Release();
  } else {
    if (1) SHOW("SHCreateItemFromParsingName failed", pathname);
  }
  file_op->Release();
  return SUCCEEDED(hr);
  // CoUninitialize() is unnecessary.
#else
  SHFILEOPSTRUCTW op = {};
  op.hwnd = nullptr;     // Hopefully this handle is not used when specifying FOF_NO_UI.
  op.wFunc = FO_DELETE;  // Use Recycle Bin if possible.
  op.pFrom = wfilenames.data();
  op.fFlags = FOF_ALLOWUNDO;
  op.fFlags |= FOF_NO_UI;
  const int ret = SHFileOperationW(&op);  // (May mysteriously hang for a few sec?).
  if (1 && ret) SHOW("SHFileOperation failed", pathname, ret);
  if (!ret) assertx(!op.fAnyOperationsAborted);
  return !ret;
#endif
#else
  return remove_file(pathname);
#endif
}

TmpFile::TmpFile(const string& suffix) {
  static std::atomic<int> s_count{0};
  for_int(i, 10'000) {
    const int lcount = ++s_count;
    _filename = sform("TmpFile.%d.%d%s%s", HH_POSIX(getpid)(), lcount, (suffix == "" ? "" : "."), suffix.c_str());
    if (!file_exists(_filename)) return;
  }
  assertnever("");
}

TmpFile::TmpFile(const string& suffix, std::istream& is) : TmpFile(suffix) {
  WFile fi(_filename);
  fi() << is.rdbuf();  // Copy the entire stream into the temporary file.
}

TmpFile::~TmpFile() {
  if (!getenv_bool("TMPFILE_KEEP")) assertx(remove_file(_filename));
}

void TmpFile::write_to(std::ostream& os) const {
  RFile fi(_filename);
  os << fi().rdbuf() << std::flush;  // Write the temporary file into the output stream.
}

// *** Quoting

// Notes on cygwin double-quote problem:
//
// It appears that the prefix (c:) of the command name affects the parsing of the arguments.
//  (here sh == /cygwin/bin/sh)
// sh -c ~/git/hh_src/bin/win/HTest\ -showargs\ \\\"ab
//  # Arg00='\ab'
// sh -c c:/hh/git/hh_src/bin/win/HTest\ -showargs\ \\\"ab
//  # Arg00='\ab'
// sh -c /hh/git/hh_src/bin/win/HTest\ -showargs\ \\\"ab
//  # Arg00='"ab'
// sh -c /cygdrive/c/hh/git/hh_src/bin/win/HTest\ -showargs\ \\\"ab\ c:/dummy
//  # Arg00='"ab'
//  # Arg01='c:/dummy'
// (PATH="$HOME/git/hh_src/bin/win:$PATH"; sh -c HTest\ -showargs\ \\\"ab\ c:/dummy)
//  # Arg00='"ab'
//  # Arg01='c:/dummy'

// When grep is invoked from Emacs, it appears as "c:\cygwin64\bin\grep -nH ...".

// Backslash all non-ordinary characters.
string quote_arg_for_sh(const string& s) {
  std::ostringstream oss;
  for_int(i, narrow_cast<int>(s.size())) {
    const char ch = s[i];
    if (character_requires_quoting(s[i])) oss << '\\';
    oss << ch;
  }
  return assertx(oss).str();
}

string quote_arg_for_shell(const string& s) {
  // Double quotes is not as general but should work in many cases for all shells.
  if (1) return portable_simple_quote(s);
  return quote_arg_for_sh(s);
}

// On Win32, used to quote each argument of a spawn() command.
static string windows_spawn_quote(const string& s) {
  if (!string_requires_quoting(s)) return s;
  std::ostringstream oss;
  oss << '"';
  for_int(i, narrow_cast<int>(s.size())) {
    const char ch = s[i];
    if (ch == '"' || ch == '\\') {  // For both " and \ , move outside double-quotes and backslash it.
      oss << '"' << '\\' << ch << '"';
    } else {
      oss << ch;
    }
  }
  oss << '"';
  if (0) SHOW("windows_spawn_quote", assertx(oss).str());
  return assertx(oss).str();
}

// On cygwin, used to quote each argument of a spawn() command.
static string cygwin_spawn_quote(const string& s) {
  if (!string_requires_quoting(s)) return s;
  std::ostringstream oss;
  oss << '"';
  for_int(i, narrow_cast<int>(s.size())) {
    const char ch = s[i];
    if (ch == '"' || ch == '\\') {  // For both " and \ , backslash it (without moving it outside double-quotes).
      oss << '\\' << ch;
    } else {
      oss << ch;
    }
  }
  oss << '"';
  if (0) SHOW("cygwin_spawn_quote", assertx(oss).str());
  return assertx(oss).str();
}

// Under Windows, must quote the arguments in spawn call so that they are properly parsed by client CRT.
// Note that we do not know ahead of time if client uses cygwin or not.
// We assume that "sh" is always a cygwin process, and launch everything else from within "sh -c".
static string spawn_quote(const string& s, bool b_client_uses_cygwin) {
  return b_client_uses_cygwin ? cygwin_spawn_quote(s) : windows_spawn_quote(s);
}

// Returns -1 on a spawn error, else the exit code (for wait_ == true) or the pid (for wait_ == false).
intptr_t my_spawn(CArrayView<string> sargv, bool wait_) {
  dummy_use(spawn_quote);
  assertx(sargv.num());
  assertx(sargv[0] != "");
  assertw(!getenv_string("CYGWIN").contains("noglob"));
#if defined(_WIN32)
  {
    const int mode = wait_ ? P_WAIT : P_NOWAIT;
    Array<std::wstring> nargv(sargv.num());
    const bool b_client_uses_cygwin = sargv[0] == "sh";  // Special processing for cygwin crt parsing.
    const bool b_client_cmd = sargv[0] == "cmd";
    // NOLINTNEXTLINE(readability-redundant-nested-if): keep the disabled statement in its own scope.
    if (b_client_uses_cygwin) {
      // 2015-11-20:
      // "Cygwin uses UTF-8 by default. To use a different character set, you need to set
      //   the LC_ALL, LC_CTYPE or LANG environment variables."
      // Not very understandable: https://cygwin.com/cygwin-ug-net/setup-locale.html
      // This next line seems to enable the launch of ffmpeg on ~/data/video/braille_*HDbrink8h.mp4
      // However, when launching exiftool, it reports "perl: warning: setting locale failed.".
      if (0) my_setenv("LC_ALL", "en_US.CP437");
    }
    if (!b_client_cmd && sargv[0].starts_with("cmd")) Warning("Unexpected cmd command");
    if (b_client_cmd && !(sargv.num() == 3 && sargv[1] == "/s/c")) {
      SHOW(sargv);
      Warning("Unexpected cmd args");
    }
    for_int(i, sargv.num()) {
      const char dq = '"';
      // Special flag "/s" in "cmd /s/c command" always expects outer quotes around command.
      const string str =
          (b_client_cmd ? (i < 2 ? sargv[i] : (dq + sargv[i] + dq)) : spawn_quote(sargv[i], b_client_uses_cygwin));
      if (0) SHOW(i, str);
      nargv[i] = utf16_from_utf8(str);
    }
    Array<const wchar_t*> argv(sargv.num() + 1);
    for_int(i, sargv.num()) argv[i] = nargv[i].c_str();
    argv.last() = nullptr;
    // Adapted from crt/system.c; env == nullptr means inherit environment.
    // One problem is that there is no way to hide the resulting console window
    //  (created if the current process does not already have a console window)
    //  because CreateProcess() call is hidden within CRT/dospawn.c and its StartupInfo structure
    //  does not specify ".wShowWindow = SW_HIDE" (https://stackoverflow.com/questions/4743559).
    return _wspawnvp(mode, utf16_from_utf8(sargv[0]).c_str(), argv.data());
  }
#else  // Unix (or cygwin).
  {
    Array<const char*> argv(sargv.num() + 1);
    argv.last() = nullptr;
    for_int(i, sargv.num()) argv[i] = sargv[i].c_str();
    if (wait_) {
      const pid_t pid = fork();
      assertx(pid >= 0);                      // Assert that fork() succeeded.
      if (!pid) {                             // If child process.
        if (0) assertx(!HH_POSIX(close)(0));  // No need to read from stdin?
        execvp(argv[0], const_cast<char**>(argv.data()));
        _exit(127);  // If exec() failed, report same exit code as failed system(); skip the atexit() handlers.
      }
      int status;
      assertx(waitpid(pid, &status, 0) == pid);
      if (!WIFEXITED(status)) return -1;          // Could have been signal.
      if (WEXITSTATUS(status) == 127) return -1;  // Exit code generated above for failed exec().
      return WEXITSTATUS(status);
    } else {
      // Async spawn is tricky; note that system("(command &)") does not report whether command was found.
      // Enhanced from http://lubutu.com/code/spawning-in-unix.
      int fd[2];
      assertx(pipe(fd) != -1);
      pid_t pid = fork();
      assertx(pid >= 0);                   // Assert that fork() succeeded  (else close(fd[0]), close(fd[1])).
      if (!pid) {                          // If child process.
        assertx(!HH_POSIX(close)(fd[0]));  // No need to read from parent process.
        pid = fork();
        if (pid > 0) {
          // Grandchild pid back to parent.
          int64_t t = pid;
          assertx(HH_POSIX(write)(fd[1], &t, sizeof(t)) == sizeof(t));
          _exit(0);
        }
        if (!pid) {                                    // Grandchild process.
          if (fcntl(fd[1], F_SETFD, FD_CLOEXEC) == 0)  // (Close pipe if exec succeeds.)
            execvp(argv[0], const_cast<char**>(argv.data()));
        }
        // Something failed: the most recent fork(), the fcntl(), or the exec().
        assertx(errno > 0);
        int64_t t = -errno;
        assertx(write(fd[1], &t, sizeof(t)) == sizeof(t));
        _exit(1);  // This exit code is not accessed by parent.
      }
      assertx(waitpid(pid, nullptr, 0) == pid);  // Reap the intermediate child, which exits immediately.
      assertx(!HH_POSIX(close)(fd[1]));          // No need to write to child process.
      pid = -1;                                  // Expect to read back a process id from child.
      for (;;) {                                 // Outputs from child or grandchild may come in any order.
        int64_t t;
        const int nread = HH_POSIX(read)(fd[0], &t, sizeof(t));
        assertx(nread >= 0);
        if (!nread) break;
        if (t < 0)
          errno = narrow_cast<int>(-t);
        else
          pid = narrow_cast<pid_t>(t);
      }
      assertx(!HH_POSIX(close)(fd[0]));
      return pid;
    }
  }
#endif
}

// Returns -1 on a spawn error, else the exit code (for wait == true) or the pid (for wait == false).
intptr_t my_sh(const string& command, bool wait) {
  assertx(command != "");
  const bool debug = getenv_bool("MY_SH_DEBUG");
  intptr_t ret = -1;
  if (debug) SHOW(command, getenv_string("PATH"));
  // SH
  if (ret < 0) ret = my_spawn(V<string>("sh", "-c", command), wait);
  // CMD
  if (0 && ret < 0) SHOW(command);
#if defined(_WIN32)
  if (ret < 0) Warning("Shell 'sh' was not found; resorting to 'cmd'");
#else
  if (ret < 0) Warning("Failed to find sh (outside WIN32); highly odd");
#endif
  if (ret < 0)
    ret = my_spawn(V<string>("cmd", "/s/c", command), wait);  // my_spawn() adds double-quotes for /s option.
  if (ret < 0 && debug) Warning("Shell 'cmd' not found");
  if (ret < 0) Warning("Could not spawn shell command (sh or cmd)");
  return ret;
}

intptr_t my_sh(CArrayView<string> sargv, bool wait) {
  assertx(sargv.num());
  string command;
  for_int(i, sargv.num()) {
    if (i) command += ' ';
    command += quote_arg_for_sh(sargv[i]);
  }
  if (0) return my_sh(command, wait);  // Inferior path because would not adapt quoting to cmd.
  // Adapt the quoting of the arguments depending on which shell is invoked.
  const bool debug = getenv_bool("MY_SH_DEBUG");
  intptr_t ret = -1;
  if (debug) SHOW(sargv, command, getenv_string("PATH"));
  // SH
  if (ret < 0) {
    ret = my_spawn(V<string>("sh", "-c", command), wait);
    if (ret < 0 && debug) Warning("Shell 'sh' not found");
  }
  // CMD
  // (cd ~/tmp; cp -p ~/bin/sys/gzip.exe .; PATH=".:$HOME/git/mesh_processing/bin/msbuild:/cygdrive/c/windows/system32:/cygdrive/c/windows"; Filtermesh ~/data/mesh/"complex file name.m" -stat)
  if (ret < 0) {
    if (1) Warning("Shell 'sh' was not found; resorting to 'cmd'");
    command = "";
    for_int(i, sargv.num()) {
      if (i) command += ' ';
      command += windows_spawn_quote(sargv[i]);  // Unsure about this.
    }
    if (0) SHOW(command);
    ret = my_spawn(V<string>("cmd", "/s/c", command), wait);  // my_spawn() adds double-quotes for /s option.
    if (ret < 0 && debug) Warning("Shell 'cmd' not found");
  }
  if (ret < 0) Warning("Could not spawn shell command (sh or cmd)");
  return ret;
}

namespace {

template <typename Ch, typename Traits = std::char_traits<Ch>>
struct basic_nullbuf : std::basic_streambuf<Ch, Traits> {
  using base_type = std::basic_streambuf<Ch, Traits>;
  using int_type = base_type::int_type;
  using traits_type = base_type::traits_type;
  int_type overflow(int_type c) override { return traits_type::not_eof(c); }
};

using nullbuf = basic_nullbuf<char>;
nullbuf null_obj;

}  // namespace

std::ostream cnull{&null_obj};

namespace {

// *** my_popen(), my_pclose()

#if !defined(_WIN32)

FILE* my_popen(const string& command, const string& mode) { return popen(command.c_str(), mode.c_str()); }

FILE* my_popen(CArrayView<string> sargv, const string& mode) {
  string command;
  for_int(i, sargv.num()) {
    if (i) command += ' ';
    command += quote_arg_for_sh(sargv[i]);
  }
  return my_popen(command, mode);
}

int my_pclose(FILE* file) { return pclose(file); }

#else  // defined(_WIN32)

// Adapt popen() to use sh if possible (rather than cmd) so that
// - it works within UNC directories;
// - it uses the '#!' convention for sh/bash/perl scripts.
// Inspired from:
// - MSDN "_pipe() example BeepFilter.Cpp"
// - popen.c in vc98/crt/src.
// - MSDN "Creating a Child Process with Redirected Input and Output"

// One cannot use any of the following characters in a file name: \ / ? : * " > < |.

// From osfinfo.c, defined in io.h:
//  intptr_t __cdecl _get_osfhandle(int fh);
//  extern "C" int __cdecl _set_osfhnd(int fh, intptr_t value);

const int tot_fd = 512;  // Max of _NHANDLE_ in internal.h.
intptr_t* popen_pid = nullptr;

template <typename Tcmd>  // const string& or CArrayView<string>.
FILE* my_popen_internal(const Tcmd& tcmd, const string& mode) {
  assertx(mode == "rb" || mode == "wb");
  const bool is_read = mode == "rb";
  if (0) SHOW(getenv_string("PATH"));
  fflush(stdout);
  fflush(stderr);
  std::cout.flush();
  std::cerr.flush();
  if (!popen_pid) popen_pid = new intptr_t[tot_fd];  // Never deleted.
  const int stdhdl = is_read ? 1 : 0;
  const int bufsize = 1024;  // Tried larger size for faster mp4 read in FF_RVideo_Implementation, but no effect.
  Vec2<int> pipes;
  assertx(!_pipe(pipes.data(), bufsize, O_BINARY | O_NOINHERIT));
  assertx(pipes[0] > 2 && pipes[0] < tot_fd && pipes[1] > 2 && pipes[1] < tot_fd);
  const int new_stdhdl = pipes[is_read ? 1 : 0];
  const int pipehdl = pipes[is_read ? 0 : 1];
  const int bu_stdhdl = HH_POSIX(dup)(stdhdl);
  assertx(bu_stdhdl > 2);
  if (0) {
    SHOW(stdhdl, pipehdl, new_stdhdl, bu_stdhdl);
    SHOW(_get_osfhandle(0), _get_osfhandle(1), _get_osfhandle(2));
    SHOW(_get_osfhandle(pipes[0]), _get_osfhandle(pipes[1]));
    SHOW(_get_osfhandle(new_stdhdl), _get_osfhandle(bu_stdhdl));
  }
  assertx(HH_POSIX(dup2)(new_stdhdl, stdhdl) >= 0);  // Success is either 0 or stdhdl depending on POSIX or Windows.
  // SetStdHandle(STD_INPUT_HANDLE & STD_OUTPUT_HANDLE) is done automatically
  //  by _set_osfhnd() called from dup2(), only for _CONSOLE_APP !
  if (stdhdl == 0) assertx(SetStdHandle(STD_INPUT_HANDLE, HANDLE(_get_osfhandle(stdhdl))));
  if (stdhdl == 1) assertx(SetStdHandle(STD_OUTPUT_HANDLE, HANDLE(_get_osfhandle(stdhdl))));
  assertx(!HH_POSIX(close)(new_stdhdl));
  if (0) {
    SHOW(_get_osfhandle(0), _get_osfhandle(1), _get_osfhandle(2));
    SHOW(_get_osfhandle(bu_stdhdl), _get_osfhandle(pipehdl));
  }
  // Ideally, child should not inherit bu_stdhdl;
  //  No easy way to do that without directly using DuplicateHandle().
  //  (pipehdl is not inherited by child process.)
  const intptr_t pid = my_sh(tcmd, false);
  if (pid < 0) {
    SHOW("Could not launch shell (not in path?)");
    return nullptr;
  }
  popen_pid[pipehdl] = pid;
  assertx(HH_POSIX(dup2)(bu_stdhdl, stdhdl) >= 0);  // Success is either 0 or stdhdl depending on posix or iso.
  // if (stdhdl == 0) assertx(SetStdHandle(STD_INPUT_HANDLE,  HANDLE(_get_osfhandle(stdhdl))));
  // if (stdhdl == 1) assertx(SetStdHandle(STD_OUTPUT_HANDLE, HANDLE(_get_osfhandle(stdhdl))));
  assertx(!HH_POSIX(close)(bu_stdhdl));
  return assertx(HH_POSIX(fdopen)(pipehdl, mode.c_str()));  // Closed by fclose() in my_pclose_internal() below.
}

int my_pclose_internal(FILE* file) {
  const int fd = HH_POSIX(fileno)(file);
  assertx(!fclose(file));
  assertx(popen_pid);
  const intptr_t proc_handle = popen_pid[fd];
  int termstat;
  const intptr_t handle = HH_POSIX(cwait)(&termstat, proc_handle, WAIT_CHILD);
  if (handle != proc_handle) return -1;
  return termstat;
}

FILE* my_popen(const string& command, const string& mode) {
  const string mode2 = mode + "b";  // Always binary format.
  return my_popen_internal(command, mode2);
}

FILE* my_popen(CArrayView<string> sargv, const string& mode) {
  const string mode2 = mode + "b";  // Always binary format.
  return my_popen_internal(sargv, mode2);
}

int my_pclose(FILE* file) { return my_pclose_internal(file); }

#endif  // defined(_WIN32)

}  // namespace

}  // namespace hh
