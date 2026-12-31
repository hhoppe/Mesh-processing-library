// -*- C++ -*-  Copyright (c) Microsoft Corporation; see LICENSE.
#ifndef MESH_PROCESSING_LIBHH_BUFFER_H_
#define MESH_PROCESSING_LIBHH_BUFFER_H_

#include <cstring>  // memcpy().
#include <streambuf>

#include "libHh/Array.h"
#include "libHh/NetworkOrder.h"

namespace hh {

// A streaming buffer open on a file descriptor.  It supports non-blocking reads on file descriptor 0 (stdin).
// It lets one peek into the buffer (not just the first character) to identify if a full data record is available.
// Such a record can be a line of text or a binary structure.
// The records are read with memcpy(), so they need no alignment.  Extracted data is not moved; instead, when the
// space after the data falls below one read size, a refill moves the remaining (unextracted) data to the
// beginning.

class Buffer : noncopyable {
 public:
  [[nodiscard]] bool eof() const { return _eof; }  // End of file.
  [[nodiscard]] bool err() const { return _err; }  // Error in a system call.
 protected:
  explicit Buffer(int fd) : _fd(fd) { assertx(_fd >= 0); }
  int _fd;  // The associated file descriptor.
  Array<char> _ar;
  int _beg{0};  // Index of the first element in _ar[].
  int _n{0};    // Number of elements in the buffer (_beg + _n <= _ar.num()).
  bool _eof{false};
  bool _err{false};

  void shift();   // Move the data to the beginning of the buffer (reclaiming the space of the extracted data).
  void expand();  // Increase the buffer size.
};

class RBuffer : public Buffer {
 public:
  explicit RBuffer(int fd);
  enum class ERefill { no, yes, other };
  [[nodiscard]] ERefill refill();
  void extract(int n);  // Have read n bytes.
  [[nodiscard]] int num() const { return _n; }
  [[nodiscard]] bool empty() const { return _n == 0; }
  [[nodiscard]] size_t size() const { return num(); }
  [[nodiscard]] char operator[](int bi) const;
  [[nodiscard]] char* data() { return _ar.data() + _beg; }  // The num() bytes in the buffer.
  [[nodiscard]] bool has_line() const;
  // The following function dies if len is not sufficient; string str includes '\n'; returns success.
  [[nodiscard]] bool extract_line(string& str);
  [[nodiscard]] char get_char(int bi) const;  // Same as operator[].
  [[nodiscard]] int get_int(int bi) const;
  [[nodiscard]] short get_short(int bi) const;
  [[nodiscard]] float get_float(int bi) const;
  void wait_for_input();
};

// A read-only std::streambuf over the data of an RBuffer, which it refills as needed (waiting for input on fd 0).
// Upon its destruction, the bytes read through it are extracted from the RBuffer, so that the RBuffer can continue
// to be parsed after a section of the input is read through an std::istream.
class RBufferStreambuf : public std::streambuf {
 public:
  explicit RBufferStreambuf(RBuffer& rbuffer) : _rbuffer(rbuffer) {}
  ~RBufferStreambuf() override { extract_consumed(); }

 protected:
  int_type underflow() override;

 private:
  RBuffer& _rbuffer;
  void extract_consumed();
};

class WBuffer : public Buffer {
 public:
  explicit WBuffer(int fd) : Buffer(fd) {}
  ~WBuffer() { assertw(!_n); }
  enum class EFlush { part, all, other };
  EFlush flush(int nb = 0);  // (nb == 0 is all)
  void put(std::string_view s);
  void put(char ch);
  void put(short i);
  void put(int i);
  void put(float f);

 private:
  void put(const void* buf, int nbytes);
};

//----------------------------------------------------------------------------

inline char RBuffer::operator[](int bi) const {
  ASSERTX(bi >= 0 && bi < _n);
  return _ar[_beg + bi];
}

inline char RBuffer::get_char(int bi) const { return (*this)[bi]; }

inline int RBuffer::get_int(int bi) const {
  ASSERTX(bi >= 0 && bi + 4 <= _n);
  int32_t i;
  std::memcpy(&i, _ar.data() + _beg + bi, sizeof(i));
  from_std(&i);
  return i;
}

inline short RBuffer::get_short(int bi) const {
  ASSERTX(bi >= 0 && bi + 2 <= _n);
  int16_t i;
  std::memcpy(&i, _ar.data() + _beg + bi, sizeof(i));
  from_std(&i);
  return i;
}

inline float RBuffer::get_float(int bi) const {
  ASSERTX(bi >= 0 && bi + 4 <= _n);
  float f;
  std::memcpy(&f, _ar.data() + _beg + bi, sizeof(f));
  from_std(&f);
  return f;
}

}  // namespace hh

#endif  // MESH_PROCESSING_LIBHH_BUFFER_H_
