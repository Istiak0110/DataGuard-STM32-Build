// In-memory card. Tests fill SD.files before calling setup().
#pragma once
#include "Arduino.h"
#include <algorithm>
#include <map>
#include <vector>

enum { FILE_READ = 1, FILE_WRITE = 2 };

using Bytes = std::vector<uint8_t>;

inline bool fakeReadError = false;

// Power cut test: after this many more bytes are written the
// power fails. Only those bytes reach the card. -1 = off.
struct PowerCut {};
inline long fakeCutAfterBytes = -1;

struct File {
  Bytes *data = nullptr;
  uint32_t position = 0;

  explicit operator bool() const { return data != nullptr; }
  uint32_t size() { return (uint32_t)data->size(); }
  void close() { data = nullptr; }

  bool seek(uint32_t target) {
    if (target > data->size()) return false;
    position = target;
    return true;
  }

  int read(void *out, uint16_t count) {
    if (fakeReadError) return -1;
    const uint32_t n = std::min<uint32_t>(count, size() - position);
    std::copy_n(data->begin() + position, n, static_cast<uint8_t *>(out));
    position += n;
    return (int)n;
  }

  size_t write(const uint8_t *in, size_t count) {
    bool cut = false;
    if (fakeCutAfterBytes >= 0) {
      if (count >= (size_t)fakeCutAfterBytes) {
        count = (size_t)fakeCutAfterBytes;
        cut = true;
      }
      fakeCutAfterBytes -= (long)count;
    }
    if (position + count > data->size()) data->resize(position + count);
    std::copy_n(in, count, data->begin() + position);
    position += (uint32_t)count;
    if (cut) throw PowerCut{};
    return count;
  }
};

struct SDClass {
  std::map<std::string, Bytes> files;
  bool present = true;

  bool begin(uint32_t) { return present; }
  bool exists(const char *name) { return files.count(name) != 0; }

  File open(const char *name, int mode) {
    File f;
    if (mode == FILE_READ && !exists(name)) return f;
    f.data = &files[name];
    if (mode == FILE_WRITE) f.position = f.size();
    return f;
  }
};
inline SDClass SD;
