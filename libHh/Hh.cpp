// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#include "libHh/Hh.h"

#include <sys/stat.h>  // struct stat and fstat()

#if defined(__MINGW32__)
#include <malloc.h>  // __mingw_aligned_malloc()
#endif

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <Windows.h>  // WideCharToMultiByte(), WC_ERR_INVALID_CHARS, OutputDebugStringW()
#include <io.h>       // isatty(), setmode(), get_osfhandle()
#else
#include <unistd.h>  // isatty(), _exit(), etc.
#endif

#include <array>
#include <atomic>
#include <cctype>    // isdigit()
#include <cerrno>    // errno
#include <charconv>  // from_chars()
#include <chrono>
#include <cstdarg>  // va_list
#include <cstring>  // memcpy(), strlen(), strerror()
#include <map>
#include <mutex>  // once_flag, call_once(), scoped_lock
#include <regex>
#include <unordered_map>
#include <vector>
#include <version>  // __cpp_lib_stacktrace, __cpp_multidimensional_subscript

#include "libHh/StringOp.h"  // replace_all(), remove_at_start(), remove_at_end()

#if defined(__cpp_lib_stacktrace)
#include <stacktrace>
#endif

// *** Check required language features

// static_assert(__cpp_explicit_this_parameter);  // C++23; not reported by _MSC_VER CL 19.44 even though supported.
static_assert(__cpp_multidimensional_subscript);  // C++23.

namespace hh {

// Compilation-time tests for assumptions present in my C++ code.
static_assert(sizeof(int) >= 4);
static_assert(sizeof(char) == 1);
static_assert(sizeof(uchar) == 1);
static_assert(sizeof(short) == 2);
static_assert(sizeof(ushort) == 2);
static_assert(sizeof(int64_t) == 8);
static_assert(sizeof(uint64_t) == 8);

// Also true now that I removed 32-bit support.
static_assert(sizeof(void*) == 8);
static_assert(sizeof(size_t) == 8);

const char* g_comment_prefix_string = "# ";  // Not `string` because it cannot be destroyed before Timers destruction.

int g_unoptimized_zero = 0;

namespace {

#if defined(__cpp_lib_stacktrace)

// Show the call stack of the current thread; the stacks of any other threads are not accessible.
void show_call_stack_internal() {
  const bool verbose = getenv_bool("STACKTRACE_VERBOSE");
  constexpr size_t max_frames = 30;  // A stack overflow would otherwise report thousands of identical frames.
  bool past_main = false;
  for (const std::stacktrace_entry& entry : std::stacktrace::current(0u, max_frames)) {
    if (past_main) break;
    string description = entry.description(), file = entry.source_file();
    // The MSVC implementation returns e.g. "HTest!hh::ParseArgs::parse+0x1f"; libstdc++ omits module and offset.
    if (const size_t i = description.find('!'); i != string::npos) description.erase(0, i + 1);
    if (const size_t i = description.rfind("+0x"); i != string::npos) description.erase(i);
    if (!verbose) {
      if (file == "" || description == "") continue;  // Omit frames lacking any debug information.
      // Note that the names may be unqualified, because libstdc++ reports the DWARF name rather than the symbol.
      const auto matches = [&](const char* s) { return description.contains(s); };
      if (matches("my_abort_handler") || matches("my_signal_handler") || matches("my_top_level_exception_filter") ||
          matches("my_CrtDbgHook") || matches("my_new_handler") || matches("my_terminate_handler") ||
          matches("show_call_stack") || matches("assertx_aux") || matches("assertt_aux") ||
          matches("_CxxThrowException") || matches("__scrt_throw_std_bad_alloc") || matches("__GI_abort") ||
          matches("__GI_raise") || matches("__pthread_kill") || description == "raise" || description == "abort")
        continue;
      if (description == "main") past_main = true;  // Show this frame but none of those below it.
    }
    for (char& ch : file)
      if (ch == '\\') ch = '/';
    std::cerr << file << "(" << entry.source_line() << "): " << description << "\n";
  }
  if (std::stacktrace::current(0u, max_frames).size() == max_frames) std::cerr << "... (truncated) ...\n";
}

#else

void show_call_stack_internal() { std::cerr << "Call stack is not available in this configuration.\n"; }

#endif  // defined(__cpp_lib_stacktrace)

}  // namespace

#if defined(_WIN32)

string utf8_from_utf16(std::wstring_view wstr) {
  if (wstr.empty()) return {};  // The conversion functions reject a zero length.
  const unsigned flags = WC_ERR_INVALID_CHARS;
  const int nwchars = narrow_cast<int>(wstr.size());
  // Convert in one pass into an upper-bound buffer: each UTF-16 code unit yields at most 3 UTF-8 bytes.
  const int max_nchars = narrow_cast<int>(wstr.size() * 3);
  string str;
  int nchars = 0;
  str.resize_and_overwrite(max_nchars, [&](char* p, size_t) noexcept {
    nchars = WideCharToMultiByte(CP_UTF8, flags, wstr.data(), nwchars, p, max_nchars, nullptr, nullptr);
    return size_t(nchars);  // It is 0 on failure.
  });
  assertx(nchars > 0);
  return str;
}

std::wstring utf16_from_utf8(std::string_view str) {
  if (str.empty()) return {};  // The conversion functions reject a zero length.
  const unsigned flags = MB_ERR_INVALID_CHARS;
  const int nchars = narrow_cast<int>(str.size());
  // Convert in one pass into an upper-bound buffer: each UTF-8 byte yields at most one UTF-16 code unit.
  std::wstring wstr;
  int nwchars = 0;
  wstr.resize_and_overwrite(nchars, [&](wchar_t* p, size_t) noexcept {
    nwchars = MultiByteToWideChar(CP_UTF8, flags, str.data(), nchars, p, nchars);
    return size_t(nwchars);  // It is 0 on failure.
  });
  assertx(nwchars > 0);
  return wstr;
}

#endif

// Name "hh::GeneralArray<T,0>" or "hh::GeneralArray<T>" (some compilers omit the default argument) by its alias
// "hh::Array<T>", and "hh::GeneralArray<T,n>" by "hh::InlinedArray<T,n>".
static string name_general_array_by_alias(string s) {
  const string key = "hh::GeneralArray<";
  for (size_t i = s.find(key); i != string::npos; i = s.find(key, i + 1)) {
    size_t j = i + key.size();
    for (int depth = 1; j < s.size(); j++) {  // Find the '>' that closes the template-argument list.
      if (s[j] == '<') depth++;
      if (s[j] == '>' && !--depth) break;
    }
    if (j >= s.size()) break;
    int k = int(j) - 1;
    while (k > int(i + key.size()) && std::isdigit(static_cast<unsigned char>(s[k]))) k--;
    const bool has_capacity = s[k] == ',' && k < int(j) - 1;  // Assumes a top-level ",digits" before the '>'.
    const bool zero_capacity = has_capacity && s.compare(k, j - k, ",0") == 0;
    if (zero_capacity) s.erase(k, j - k);
    s.replace(i, key.size(), has_capacity && !zero_capacity ? "hh::InlinedArray<" : "hh::Array<");
  }
  return s;
}

static string beautify_type_name(string s) {
  // SHOW(s);
  // ** general:
  s = replace_all(s, "class ", "");
  s = replace_all(s, "struct ", "");
  s = replace_all(s, " >", ">");
  s = replace_all(s, ", ", ",");
  s = replace_all(s, " *", "*");
  s = std::regex_replace(s, std::regex("std::_[A-Z_][A-Za-z0-9_]*::"), "std::");
  s = name_general_array_by_alias(s);
  // ** win:
  s = replace_all(s, "std::basic_string<char,std::char_traits<char>,std::allocator<char>>", "std::string");
  // E.g. "class Map<class MVertex * __ptr64,float,struct std::hash<class MVertex * __ptr64>,struct std::equal_to<class MVertex * __ptr64>>"
  // s = replace_all(s, ",std::hash<int>,std::equal_to<int> ", "");
  s = std::regex_replace(s, std::regex(",std::hash<.*?>,std::equal_to<.*?>>"), ">");
  s = replace_all(s, "* __ptr64", "*");
  s = replace_all(s, "__int64", "int64");
  s = replace_all(s, "char const", "const char");
  // ** gcc:
  s = replace_all(s, "std::__cxx11::", "std::");  // GNUC 5.2; e.g. std::__cxx11::string.
  s = replace_all(s, "std::basic_string<char>", "std::string");
  s = replace_all(s, ",std::hash<int>,std::equal_to<int>>", ">");
  s = replace_all(s, ",std::hash<std::string>,std::equal_to<std::string>>", ">");
  s = replace_all(s, "short unsigned int", "unsigned short");  // As named by clang and MSVC.
  s = replace_all(s, "short int", "short");
  s = replace_all(s, "long long", "int64");
  s = replace_all(s, "int64 int", "int64");
  s = replace_all(s, "int64 unsigned int", "unsigned int64");
  // ** clang:
  s = replace_all(s, "hh::Map<string,string>", "hh::Map<std::string,std::string>");
  // ** Apple clang:
  s = replace_all(s, "std::__1::basic_string<char>", "std::string");
  // ** cygwin 64-bit:
  if (sizeof(long) == 8) {  // defined(__LP64__)
    s = replace_all(s, "long unsigned int", "unsigned int64");
    s = replace_all(s, "long int", "int64");
  }
  // ** Google:
  s = replace_all(s, "basic_string<char,std::char_traits<char>,std::allocator<char>>", "std::string");
  // ** Google Forge:
  if (sizeof(long) == 8) {
    s = replace_all(s, "unsigned long", "unsigned int64");
    s = replace_all(s, "long", "int64");
  }
  // ** all:
  if (0) {
    s = replace_all(s, "std::", "");
    s = replace_all(s, "hh::", "");
    s = replace_all(s, "std::string", "string");
  }
  return s;
}

namespace details {

string forward_slash(const string& s) { return replace_all(s, "\\", "/"); }

string extract_function_type_name(string s) {
  // See experiments in ~/git/hh_src/test/misc/test_compile_time_type_name.cpp
  // Maybe "clang -std=gnu++11" was required for __PRETTY_FUNCTION__ to give adorned function name.
  s = replace_all(s, "std::__cxx11::", "std::");  // GNUC 5.2; e.g. std::__cxx11::string.
  // GOOGLE3: versioned libstdc++ or libc++.
  s = std::regex_replace(s, std::regex("std::_[A-Z_][A-Za-z0-9_]*::"), "std::");
  if (remove_at_start(s, "hh::details::TypeNameAux<")) {  // _MSC_VER
    if (!remove_at_end(s, ">::name")) assertnever(SSHOW(s));
    remove_at_end(s, " ");  // Possible space for complex types.
  } else if (remove_at_start(s, "static std::string hh::details::TypeNameAux<T>::name() [with T = ")) {  // GNUC.
    if (!remove_at_end(s, "; std::string = std::basic_string<char>]")) assertnever(SSHOW(s));
  } else if (remove_at_start(s, "static string hh::details::TypeNameAux<T>::name() [with T = ")) {  // Google opt.
    auto i = s.find("; ");
    if (i == string::npos) assertnever(SSHOW(s));
    s.erase(i);
    remove_at_end(s, " ");  // Possible space.
  } else if (remove_at_start(s, "static std::string hh::details::TypeNameAux<") ||
             remove_at_start(s, "static string hh::details::TypeNameAux<")) {  // Clang.
    auto i = s.find(">::name() [T = ");
    if (i == string::npos) assertnever(SSHOW(s));
    s.erase(i);
    remove_at_end(s, " ");  // Possible space for complex types.
  } else if (s == "name") {
    assertnever(SSHOW(s));
  }
  s = beautify_type_name(s);
  return s;
}

}  // namespace details

namespace {

// Maintains a set of functions, which are called upon program termination or when hh_clean_up() is called.
class CleanUp {
 public:
  using Function = void (*)();
  static void register_function(Function function) { instance()._functions.push_back(function); }
  static void flush() {
    // A function may register another one, e.g., the first Timer to terminate registers the summary of timers.
    auto& functions = instance()._functions;
    for (size_t i = 0; i < functions.size(); i++) functions[i]();  // NOLINT(modernize-loop-convert)
  }
  ~CleanUp() = delete;

 private:
  static CleanUp& instance() {
    static CleanUp& object = *new CleanUp;
    return object;
  }
  CleanUp() { std::atexit(flush); }
  std::vector<Function> _functions;
};

// Returns true if the warning message matches the regular expression in the environment variable ASSERTW_IGNORE.
// The statics are never destroyed, because the summary of warnings also calls this function during program exit,
// after the destruction of any static constructed later than the Warnings object.
bool warning_is_ignored(const string& message) {
  static const string& pattern = *new string(getenv_string("ASSERTW_IGNORE"));
  if (pattern == "") return false;
  static const std::regex& regex = *[&] {
    try {
      return new std::regex(pattern);
    } catch (const std::regex_error& e) {
      assertnever("Invalid regular expression in ASSERTW_IGNORE='" + pattern + "': " + e.what());
    }
  }();
  return std::regex_search(message, regex);
}

class Warnings {
 public:
  static int increment_count(const char* s) { return instance().increment_count_(s); }
  static void flush() { instance().flush_internal(); }
  ~Warnings() = delete;

 private:
  static Warnings& instance() {
    static Warnings& warnings = *new Warnings;
    return warnings;
  }
  Warnings() { hh_at_clean_up(Warnings::flush); }
  int increment_count_(const char* s) {
    std::scoped_lock lock(_mutex);
    return ++_map[s];
  }
  void flush_internal() {
    struct string_less {  // Lexicographic comparison; deterministic, unlike pointer comparison.
      bool operator()(const void* s1, const void* s2) const {
        return strcmp(static_cast<const char*>(s1), static_cast<const char*>(s2)) < 0;
      }
    };
    std::map<const char*, int, string_less> sorted_map;
    for (const auto& [s, n] : _map)
      if (!warning_is_ignored(details::forward_slash(s))) sorted_map.emplace(s, n);
    _map.clear();
    if (sorted_map.empty()) return;
    const auto show_local = getenv_bool("HH_HIDE_SUMMARIES") ? showff : showdf;
    show_local("Summary of warnings:\n");
    for (const auto& [s, n] : sorted_map) show_local(" %5d '%s'\n", n, details::forward_slash(s).c_str());
  }
  std::mutex _mutex;
  std::unordered_map<const char*, int> _map;
};

}  // namespace

void hh_at_clean_up(void (*function)()) { CleanUp::register_function(function); }

void hh_clean_up() { CleanUp::flush(); }

void details::assertx_aux2(const char* s) noexcept {
  showf("Fatal assertion error: %s\n", details::forward_slash(s).c_str());
  if (errno) std::cerr << "possible error: " << std::strerror(errno) << "\n";
  show_possible_win32_error();
  abort();
}

// We use "const char*" rather than "string" for efficiency of hashing in Warnings.
// Returns true if this is the first time the warning message is printed.
bool details::assertw_aux2(const char* s) {
  static const bool warn_just_once = !getenv_bool("ASSERTW_VERBOSE");
  const int count = Warnings::increment_count(s);
  if (count > 1 && warn_just_once) return false;
  const string message = details::forward_slash(s);
  if (warning_is_ignored(message)) return false;
  showf("assertion warning: %s\n", message.c_str());
  static const bool assertw_abort = getenv_bool("ASSERTW_ABORT") || getenv_bool("ASSERT_ABORT");
  if (assertw_abort) {
    my_setenv("ASSERT_ABORT", "1");
    assertx_aux2(s);
  }
  return true;
}

// May return nullptr.
void* aligned_malloc(size_t alignment, size_t size) {
  // Satisfy the strictest implementation: the macOS std::aligned_alloc() fails (EINVAL) for an alignment smaller
  // than sizeof(void*), and the C standard requires the size to be a multiple of the alignment.
  alignment = max(alignment, sizeof(void*));
  size = (size + alignment - 1) / alignment * alignment;
  // See https://stackoverflow.com/questions/3839922/aligned-malloc-in-gcc
#if defined(_MSVC_STL_VERSION)  // 2024: Visual Studio still does not support std::aligned_alloc().
  return _aligned_malloc(size, alignment);
#elif defined(__MINGW32__)  // 2024: mingw also lacks it.
  return __mingw_aligned_malloc(size, alignment);
#else
  return std::aligned_alloc(alignment, size);
#endif
}

void aligned_free(void* p) {
#if defined(_MSVC_STL_VERSION)
  _aligned_free(p);
#elif defined(__MINGW32__)
  __mingw_aligned_free(p);
#else
  std::free(p);
#endif
}

std::istream& my_getline(std::istream& is, string& line, bool dos_eol_warnings) {
  // Note that getline() always begins by clearing the string.
  std::getline(is, line);  // Already creates its own sentry project (with noskipws == true).
  if (is.bad()) throw std::runtime_error("Error while reading a line of input");  // It is not the end of the file.
  if (is && line.size() && line.back() == '\r') {
    line.pop_back();
    if (dos_eol_warnings) {
      static const bool ignore_dos_eol = getenv_bool("IGNORE_DOS_EOL");
      if (!ignore_dos_eol) Warning("my_getline: stripping out control-M from DOS file");
    }
  }
  return is;
}

namespace details {

void show_cerr_and_debug(const string& s) {
  std::cerr << s;
#if defined(_WIN32)
  // May display in debug window if such a window is present; otherwise does nothing.
  OutputDebugStringW(utf16_from_utf8(s).c_str());
#endif
}

}  // namespace details

static HH_PRINTF_ATTRIBUTE(1, 0) string vsform(const char* format, std::va_list ap) {
  std::array<char, 256> stackbuf;  // Stack-based buffer that is big enough most of the time.
  std::va_list ap2;
  va_copy(ap2, ap);
  const int n = vsnprintf(stackbuf.data(), stackbuf.size(), format, ap2);
  va_end(ap2);
  if (n < 0) assertnever("sform: likely a format error in '" + string(format) + "'");
  string str;
  if (size_t(n) < stackbuf.size()) {         // It fit (and wrote '\0' at stackbuf[n]).
    str.assign(stackbuf.data(), size_t(n));  // We do not need to copy the trailing '\0'.
  } else {  // Grow without zero-initializing the new characters, and format directly into the buffer.
    int n2 = 0;
    str.resize_and_overwrite(n + 1, [&](char* p, size_t buf_size) noexcept {
      n2 = vsnprintf(p, buf_size, format, ap);  // Writes '\0' at p[n], which is within the requested size.
      return size_t(n);
    });
    assertx(n2 == n);
  }
  return str;
}

static HH_PRINTF_ATTRIBUTE(2, 0) void vssform(string& str, const char* format, std::va_list ap) {
  int n = 0;
  bool did_fit = false;
  // Format into the string's whole buffer (its capacity, not merely its size) to usually avoid a second vsnprintf().
  str.resize_and_overwrite(str.capacity(), [&](char* p, size_t buf_size) noexcept {
    std::va_list ap2;
    va_copy(ap2, ap);
    n = vsnprintf(p, buf_size + 1, format, ap2);  // The writable range is [p, p + buf_size], inclusive.
    va_end(ap2);
    did_fit = size_t(n) <= buf_size;  // Note that a negative n converts to a huge size_t, hence false.
    return did_fit ? size_t(n) : 0;   // Discard the content unless it fit.
  });
  if (n < 0) assertnever("ssform/csform: likely a format error in '" + string(format) + "'");
  if (!did_fit) {  // Grow and format again.
    int n2 = 0;
    str.resize_and_overwrite(n + 1, [&](char* p, size_t buf_size) noexcept {
      n2 = vsnprintf(p, buf_size, format, ap);  // Writes '\0' at p[n], which is within the requested size.
      return size_t(n);
    });
    assertx(n2 == n);
  }
}

HH_PRINTF_ATTRIBUTE(1, 2) string sform(const char* format, ...) {
  std::va_list ap;
  va_start(ap, format);
  string s = vsform(format, ap);
  va_end(ap);
  return s;
}

string sform_nonliteral(const char* format, ...) {
  std::va_list ap;
  va_start(ap, format);
  // Disabling the diagnostic is unnecessary in gcc because it makes an exception when
  //  the call makes use of a std::va_list (i.e. "ap").
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wformat-nonliteral"
#endif
  string s = vsform(format, ap);
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
  va_end(ap);
  return s;
}

HH_PRINTF_ATTRIBUTE(2, 3) const string& ssform(string& str, const char* format, ...) {
  std::va_list ap;
  va_start(ap, format);
  vssform(str, format, ap);
  va_end(ap);
  return str;
}

HH_PRINTF_ATTRIBUTE(2, 3) const char* csform(string& str, const char* format, ...) {
  std::va_list ap;
  va_start(ap, format);
  vssform(str, format, ap);
  va_end(ap);
  return str.c_str();
}

// Problem from https://stackoverflow.com/questions/3366978/what-is-wrong-with-this-recursive-va-arg-code ?
// See https://www.c-faq.com/varargs/handoff.html

HH_PRINTF_ATTRIBUTE(1, 2) void showf(const char* format, ...) {
  std::va_list ap;
  va_start(ap, format);
  const string s = vsform(format, ap);
  va_end(ap);
  details::show_cerr_and_debug(s);
}

// Returns true if the file descriptor is a terminal, including the pseudo-terminal of a Cygwin or MSYS2 shell.
[[nodiscard]] static bool is_terminal(int fd) {
  if (HH_POSIX(isatty)(fd)) return true;  // On _WIN32, isatty() often returns 64.
#if defined(_WIN32)
  // A Cygwin pseudo-terminal appears to a native program as a pipe, for which isatty() returns 0, but which has a
  // name such as "\cygwin-e022582115c10879-pty0-to-master-nat".
  HANDLE handle = reinterpret_cast<HANDLE>(_get_osfhandle(fd));
  if (GetFileType(handle) != FILE_TYPE_PIPE) return false;
  struct {
    FILE_NAME_INFO info;
    wchar_t remainder[MAX_PATH];  // Space for the rest of info.FileName.
  } buffer = {};
  if (!GetFileInformationByHandleEx(handle, FileNameInfo, &buffer, sizeof(buffer))) return false;
  // Copy the name because FileName is only 4-byte aligned, but wmemcmp() in the Windows SDK reads 8 bytes at a time.
  const std::wstring name(buffer.info.FileName, buffer.info.FileNameLength / sizeof(wchar_t));
  return (name.starts_with(L"\\cygwin-") || name.starts_with(L"\\msys-")) && name.contains(L"-pty");
#else
  return false;
#endif
}

static bool isafile(int fd) {
#if defined(_WIN32)
  assertx(fd >= 0);
  HANDLE handle = reinterpret_cast<HANDLE>(_get_osfhandle(fd));
  BY_HANDLE_FILE_INFORMATION hfinfo = {};
  if (!GetFileInformationByHandle(handle, &hfinfo)) return false;
  // 2004-10-06 XPSP2: pipe returns true above; detect this using the peculiar file information:
  if (hfinfo.dwVolumeSerialNumber == 0 && hfinfo.ftCreationTime.dwHighDateTime == 0 &&
      hfinfo.ftCreationTime.dwLowDateTime == 0 && hfinfo.nFileSizeHigh == 0 && hfinfo.nFileSizeLow == 0)
    return false;
  return true;
#else   // Cygwin or Unix.
  struct stat statbuf;
  if (fstat(fd, &statbuf)) return false;  // E.g., the descriptor is closed.
  return !HH_POSIX(isatty)(fd) && !S_ISFIFO(statbuf.st_mode) && !S_ISSOCK(statbuf.st_mode);
#endif  // defined(_WIN32)
}

// Scenarios:
//   command-line                       isatty1 isatty2 same    isf1    isf2    cout    cerr    want_ff
//   app                                1       1       1       0       0       0       1       0
//   app >file                          0       1       0       1       0       1       1       1
//   app | app2                         0       1       0       0       0       1       1       1
//   app 2>file                         1       0       0       0       1       1       1       0
//   app 2>file | app2                  0       0       0       0       1       1       1       1
//   app >&file                         0       0       1       1       1       0       1       1
//   app |& app2                        0       0       1       0       0       0       1       0(*A)
//   (app | app2) |& app3               0       0       0       0       0       1       1       1
//   (app >file) |& app2                0       0       0       1       0       1       1       1
//   (app >file) >&file2                0       0       0       1       1       1       1       1
//
// Difficulty: in a shell without a pseudo-terminal (e.g. "M-x shell" or "M-x compile" in Emacs on Windows), we
// always see isatty1=0 and isatty2=0, so "app" is indistinguishable from "app |& app2".  We favor the more common
// "app", for which showff() output would be a distraction; consequently, "app |& app2" omits that output (*A).
//
// If such shells no longer matter, two compromises can be removed:
// - Let want_ff = !isatty1 in all cases, which gives the desired want_ff=1 for "app |& app2".  (Then, "app" run
//   without a pseudo-terminal also writes the showff() output.)
// - Let stdout_and_stderr_share_file_or_pipe() also detect a shared pipe on _WIN32; see the comment there.

// Set by keep_diagnostics_out_of_stdout(), which must precede determine_stdout_stderr_needs().
static bool g_keep_diagnostics_out_of_stdout = false;
static bool g_stdout_stderr_needs_determined = false;

// Returns true if stdout and stderr are the same regular file, pipe, or socket (e.g. "app >&file" or
// "app 2>&1 | app2"), but not the same terminal or null device.  On _WIN32, only the same disk file is detected.
// Although GetFileInformationByHandle() also identifies a shared pipe (by its nFileIndexLow), in a shell without a
// pseudo-terminal the command "app -toply" has such a shared pipe and must not be rejected.  If such shells no
// longer matter, we could accept FILE_TYPE_PIPE too, if !is_terminal(1).
static bool stdout_and_stderr_share_file_or_pipe() {
#if defined(_WIN32)
  HANDLE handle1 = reinterpret_cast<HANDLE>(_get_osfhandle(1)), handle2 = reinterpret_cast<HANDLE>(_get_osfhandle(2));
  BY_HANDLE_FILE_INFORMATION hfinfo1{}, hfinfo2{};
  return GetFileType(handle1) == FILE_TYPE_DISK && GetFileType(handle2) == FILE_TYPE_DISK &&
         GetFileInformationByHandle(handle1, &hfinfo1) && GetFileInformationByHandle(handle2, &hfinfo2) &&
         hfinfo1.dwVolumeSerialNumber == hfinfo2.dwVolumeSerialNumber &&
         hfinfo1.nFileIndexHigh == hfinfo2.nFileIndexHigh && hfinfo1.nFileIndexLow == hfinfo2.nFileIndexLow;
#else
  struct stat statbuf1 = {}, statbuf2 = {};
  if (fstat(1, &statbuf1) || fstat(2, &statbuf2)) return false;
  const auto mode = statbuf1.st_mode;
  return (S_ISREG(mode) || S_ISFIFO(mode) || S_ISSOCK(mode)) && statbuf1.st_dev == statbuf2.st_dev &&
         statbuf1.st_ino == statbuf2.st_ino;
#endif
}

void keep_diagnostics_out_of_stdout() {
  if (g_stdout_stderr_needs_determined)
    assertnever("keep_diagnostics_out_of_stdout() must be called before any diagnostics are shown");
  // The diagnostics written to std::cerr, including warnings and assertion failures, would corrupt the data.
  if (stdout_and_stderr_share_file_or_pipe())
    assertnever("Data written to stdout cannot share its file or pipe with stderr (e.g. as with '>&' or '2>&1')");
  g_keep_diagnostics_out_of_stdout = true;
}

void keep_diagnostics_out_of_stdout_if_arg(int argc, const char** argv, std::string_view option) {
  for_intL(i, 1, argc) {
    if (argv[i] == option) {
      keep_diagnostics_out_of_stdout();
      return;
    }
  }
}

static void determine_stdout_stderr_needs(bool& pneed_cout, bool& pneed_cerr, bool& pwant_ff) {
  g_stdout_stderr_needs_determined = true;
  bool need_cout, need_cerr, want_ff;
  const bool isatty1 = is_terminal(1), isatty2 = is_terminal(2);
  bool same_cout_cerr;
  {
#if defined(_WIN32)
    BY_HANDLE_FILE_INFORMATION hfinfo1{}, hfinfo2{};
    same_cout_cerr = GetFileInformationByHandle(reinterpret_cast<HANDLE>(_get_osfhandle(1)), &hfinfo1) &&
                     GetFileInformationByHandle(reinterpret_cast<HANDLE>(_get_osfhandle(2)), &hfinfo2) &&
                     hfinfo1.dwVolumeSerialNumber == hfinfo2.dwVolumeSerialNumber &&
                     hfinfo1.nFileIndexHigh == hfinfo2.nFileIndexHigh &&
                     hfinfo1.nFileIndexLow == hfinfo2.nFileIndexLow;
    // You can compare the VolumeSerialNumber and FileIndex members returned in the
    //  BY_HANDLE_FILE_INFORMATION structure to determine if two paths map to the same target.
#else
    struct stat statbuf1 = {}, statbuf2 = {};
    same_cout_cerr = assertw(!fstat(1, &statbuf1)) && assertw(!fstat(2, &statbuf2)) &&
                     statbuf1.st_dev == statbuf2.st_dev && statbuf1.st_ino == statbuf2.st_ino;
    // SHOW(statbuf1.st_dev, statbuf2.st_dev, statbuf1.st_ino, statbuf2.st_ino);
#endif
  }
  need_cerr = true;
  need_cout = !same_cout_cerr;
  // If stdout and stderr share a pipe, it may be that of a shell without a pseudo-terminal (*A).
  want_ff = same_cout_cerr ? isafile(1) : !isatty1;
  // The environment variable could be set in main() by my_setenv(), but it then also affects child processes.
  if (g_keep_diagnostics_out_of_stdout || getenv_bool("NO_DIAGNOSTICS_IN_STDOUT")) {
    need_cout = false;
    want_ff = false;
  }
  if (getenv_bool("SHOW_NEED_COUT"))
    SHOW(isatty1, isatty2, same_cout_cerr, isafile(1), isafile(2), need_cout, need_cerr, want_ff);
  pneed_cout = need_cout;
  pneed_cerr = need_cerr;
  pwant_ff = want_ff;
}

namespace {

// The text written so far by showdf() and showff(), for diagnostics_transcript().
std::mutex g_transcript_mutex;
string g_transcript;

void append_to_transcript(std::string_view s) {
  const std::scoped_lock lock(g_transcript_mutex);
  g_transcript += s;
}

}  // namespace

string diagnostics_transcript() {
  string transcript;
  {
    const std::scoped_lock lock(g_transcript_mutex);
    transcript = g_transcript;
  }
  string result;
  std::string_view s = transcript;
  const std::string_view prefix = g_comment_prefix_string;
  while (s != "") {
    const size_t i = s.find('\n');
    std::string_view line = s.substr(0, i);
    while (line != "" && (line.back() == ' ' || line.back() == '\r')) line.remove_suffix(1);
    // A multi-line diagnostic (e.g., the header of the command line) already has the prefix on its later lines.
    if (line.starts_with(prefix)) line.remove_prefix(prefix.size());
    result.append(line).append("\n");
    if (i == std::string_view::npos) break;
    s.remove_prefix(i + 1);
  }
  return result;
}

HH_PRINTF_ATTRIBUTE(1, 2) void showdf(const char* format, ...) {
  static bool need_cout, need_cerr, want_ff;
  static std::once_flag flag;
  std::call_once(flag, determine_stdout_stderr_needs, std::ref(need_cout), std::ref(need_cerr), std::ref(want_ff));
  std::va_list ap;
  va_start(ap, format);
  const string s0 = vsform(format, ap);
  va_end(ap);
  append_to_transcript(s0);
  const string s = g_comment_prefix_string + s0;
  if (need_cout) std::cout << s;
  if (need_cerr) std::cerr << s;
#if defined(_WIN32)
  OutputDebugStringW(utf16_from_utf8(s).c_str());
#endif
}

HH_PRINTF_ATTRIBUTE(1, 2) void showff(const char* format, ...) {
  static bool need_cout, need_cerr, want_ff;
  static std::once_flag flag;
  std::call_once(flag, determine_stdout_stderr_needs, std::ref(need_cout), std::ref(need_cerr), std::ref(want_ff));
  std::va_list ap;
  va_start(ap, format);
  const string s0 = vsform(format, ap);
  va_end(ap);
  append_to_transcript(s0);
  if (!want_ff) return;
  std::cout << g_comment_prefix_string << s0;
}

unique_ptr<char[]> make_unique_c_string(const char* s) {
  if (!s) return nullptr;
  const size_t size = strlen(s) + 1;
  auto s2 = std::make_unique_for_overwrite<char[]>(size);
  std::memcpy(s2.get(), s, size);
  return s2;
}

namespace {

// Unlike std::strtol(), std::strtof(), and std::strtod(), std::from_chars() is independent of the locale, accepts
// denormal values, and reports a missing value; but it does not skip leading whitespace or a '+' sign, so these
// are skipped here.
template <typename T> bool number_from_chars_impl(const char*& s, const char* end, T& value) {
  const char* p = s;
  while (p < end && std::isspace(static_cast<unsigned char>(*p))) p++;
  if (end - p >= 2 && *p == '+' && p[1] != '-') p++;
  const auto [pend, ec] = std::from_chars(p, end, value);
  if (ec != std::errc{}) return false;
  s = pend;
  return true;
}

}  // namespace

int int_from_chars(const char*& s) {
  int value;
  if (!number_from_chars_impl(s, s + strlen(s), value)) assertnever("Cannot parse int in '" + string(s) + "'");
  return value;
}

unsigned uint_from_chars(const char*& s) {
  unsigned value;
  if (!number_from_chars_impl(s, s + strlen(s), value)) assertnever("Cannot parse unsigned in '" + string(s) + "'");
  return value;
}

bool real_from_chars(const char*& s, const char* end, float& value) { return number_from_chars_impl(s, end, value); }

bool real_from_chars(const char*& s, const char* end, double& value) { return number_from_chars_impl(s, end, value); }

float float_from_chars(const char*& s) {
  float value;
  if (!real_from_chars(s, s + strlen(s), value)) assertnever("Cannot parse float in '" + string(s) + "'");
  return value;
}

double double_from_chars(const char*& s) {
  double value;
  if (!real_from_chars(s, s + strlen(s), value)) assertnever("Cannot parse double in '" + string(s) + "'");
  return value;
}

void assert_no_more_chars(const char* s, std::string_view s_orig) {
  while (std::isspace(static_cast<unsigned char>(*s))) s++;
  if (*s)
    assertnever("When parsing '" + string(s_orig) + "', found unexpected trailing characters '" + string(s) + "'");
}

static bool check_bool(const char* s) {
  if (!strcmp(s, "0")) return true;
  if (!strcmp(s, "1")) return true;
  if (!strcmp(s, "true")) return true;
  if (!strcmp(s, "false")) return true;
  return false;
}

int to_int(const char* s0) {
  const char* s = s0;
  const int value = int_from_chars(s);
  assert_no_more_chars(s, s0);
  return value;
}

unsigned to_uint(const char* s0) {
  const char* s = s0;
  const unsigned value = uint_from_chars(s);
  assert_no_more_chars(s, s0);
  return value;
}

float to_float(const char* s0) {
  const char* s = s0;
  const float value = float_from_chars(s);
  assert_no_more_chars(s, s0);
  return value;
}

double to_double(const char* s0) {
  const char* s = s0;
  const double value = double_from_chars(s);
  assert_no_more_chars(s, s0);
  return value;
}

void my_setenv(const string& name, const string& value) {
  assertx(name != "");
#if defined(_WIN32)
  // The wide CRT environment keeps the UTF-8 encoding; the narrow one would interpret it in the ANSI code page.
  // An empty value removes the variable; the CRT copies the strings and keeps _environ and _wenviron in sync.
  assertx(!_wputenv_s(utf16_from_utf8(name).c_str(), utf16_from_utf8(value).c_str()));
#else
  if (value == "")
    unsetenv(name.c_str());
  else
    setenv(name.c_str(), value.c_str(), 1);
#endif
}

namespace {

// The time of the static initialization of this file, before main().
const std::chrono::steady_clock::time_point k_timeline_start = std::chrono::steady_clock::now();

// Return the UTF-8 value of an environment variable, or nullopt if the variable is undefined.
[[nodiscard]] std::optional<string> getenv_utf8(const string& name) {
#if defined(_WIN32)
  // The narrow getenv() would return the value converted to the ANSI code page rather than UTF-8.
  const wchar_t* const s = _wgetenv(utf16_from_utf8(name).c_str());
  if (!s) return {};
  return utf8_from_utf16(s);
#else
  const char* const s = getenv(name.c_str());
  if (!s) return {};
  return s;
#endif
}

}  // namespace

void stamp_timeline(const char* label) {
  for (const char* s = label; *s; s++) assertx(!std::isspace(static_cast<unsigned char>(*s)));
  static const bool enabled = getenv_bool("HH_TIMELINE");
  if (!enabled) return;
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - k_timeline_start).count();
  const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
  std::cerr << sform("HH_TIMELINE %-20s %8.4f %.1f\n", label, elapsed, ms) << std::flush;
}

bool getenv_bool(const string& name, bool vdefault, bool warn) {
  const std::optional<string> s = getenv_utf8(name);
  if (!s) return vdefault;
  if (*s == "") assertnever("Environment variable '" + name + "' is empty; set it to 0 or 1 or leave it undefined");
  assertx(check_bool(s->c_str()));
  if (warn) showf("Environment variable '%s=%s' overrides default value '%d'\n", name.c_str(), s->c_str(), vdefault);
  return *s == "1" || *s == "true";
}

int getenv_int(const string& name, int vdefault, bool warn) {
  const std::optional<string> s = getenv_utf8(name);
  if (!s) return vdefault;
  if (*s == "")
    assertnever("Environment variable '" + name + "' is empty; set it to an integer or leave it undefined");
  const int v = to_int(s->c_str());
  if (warn) showf("Environment variable '%s=%d' overrides default value '%d'\n", name.c_str(), v, vdefault);
  return v;
}

float getenv_float(const string& name, float vdefault, bool warn) {
  const std::optional<string> s = getenv_utf8(name);
  if (!s) return vdefault;
  const float v = to_float(s->c_str());
  // static std::unordered_map<string, int> map; if (warn && !map[name]++) ..
  if (warn) showf("Environment variable '%s=%g' overrides default value '%g'\n", name.c_str(), v, vdefault);
  return v;
}

string getenv_string(const string& name, const string& vdefault, bool warn) {
  const std::optional<string> s = getenv_utf8(name);
  if (!s) return vdefault;
  if (warn) {
    showf("Environment variable '%s=%s' overrides default value '%s'\n", name.c_str(), s->c_str(), vdefault.c_str());
  }
  return *s;
}

void show_possible_win32_error() {
#if defined(_WIN32)
  if (k_debug && GetLastError() != NO_ERROR) {
    unsigned last_error = GetLastError();
    std::array<char, 2000> msg;
    int result = 0;
    if (last_error >= 12000 && last_error <= 12175)
      result =
          FormatMessageA(FORMAT_MESSAGE_FROM_HMODULE | FORMAT_MESSAGE_IGNORE_INSERTS, GetModuleHandleA("wininet.dll"),
                         last_error, 0, msg.data(), int(msg.size() - 1), nullptr);
    else
      result = FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, last_error,
                              MAKELANGID(LANG_ENGLISH, SUBLANG_ENGLISH_US), msg.data(), int(msg.size() - 1), nullptr);
    if (!result) {
      SHOW(last_error);  // Numeric code.
      if (GetLastError() == ERROR_MR_MID_NOT_FOUND) {
        strncpy(msg.data(), "(error code not found)", msg.size() - 1);
        msg.back() = '\0';
      } else {
        strncpy(msg.data(), "(FormatMessage failed)", msg.size() - 1);
        msg.back() = '\0';
        SHOW(GetLastError());  // Numeric codes.
      }
    }
    showf("possible win32 error: %s", msg.data());
  }
#endif
}

void show_call_stack() {
  static std::atomic_flag in_progress;
  if (in_progress.test_and_set()) return;
  show_call_stack_internal();
  in_progress.clear();
}

[[noreturn]] void exit_immediately(int code) { _exit(code); }

}  // namespace hh
