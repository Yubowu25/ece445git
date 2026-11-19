#pragma once

#include <cstddef>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace stub {
inline std::map<std::string, std::vector<unsigned char>>& savedPreferences() {
  static std::map<std::string, std::vector<unsigned char>> records;
  return records;
}
}

// The tracker sketches share one namespace and use distinct calibration keys.
class Preferences {
 public:
  bool begin(const char*, bool readOnly) { return !readOnly || !stub::savedPreferences().empty(); }
  void end() {}
  std::size_t getBytesLength(const char* key) {
    const auto& records = stub::savedPreferences();
    const auto it = records.find(key);
    return it == records.end() ? 0 : it->second.size();
  }
  std::size_t getBytes(const char* key, void* target, std::size_t size) {
    const auto& records = stub::savedPreferences();
    const auto it = records.find(key);
    if (it == records.end() || it->second.size() > size) return 0;
    const auto& bytes = it->second;
    std::memcpy(target, bytes.data(), bytes.size());
    return bytes.size();
  }
  std::size_t putBytes(const char* key, const void* source, std::size_t size) {
    const auto* bytes = static_cast<const unsigned char*>(source);
    stub::savedPreferences()[key].assign(bytes, bytes + size);
    return size;
  }
};
