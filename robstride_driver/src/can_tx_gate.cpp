#include "can_tx_gate.hpp"

#include <cstdlib>
#include <string>

#if defined(__unix__) || defined(__APPLE__)
#include <dlfcn.h>
#endif

namespace robstride_driver
{
namespace detail
{
namespace
{

#if defined(__unix__) || defined(__APPLE__)
using MutexLookup = std::mutex * (*)();

MutexLookup lookup_in_library(const char * library)
{
  void * handle = dlopen(library, RTLD_NOW | RTLD_LOCAL);
  if (!handle) {return nullptr;}
  auto lookup = reinterpret_cast<MutexLookup>(
    dlsym(handle, "can_tx_serializer_publish_mutex"));
  if (!lookup) {dlclose(handle);}
  return lookup;
}

MutexLookup find_lookup()
{
  if (auto * lookup = lookup_in_library("libcan_tx_serializer.so")) {
    return lookup;
  }
  // colcon test runs a package with only its own dependencies in the
  // environment.  The serializer can also sit next to the robstride_driver
  // install prefix, so check the ament prefixes for that layout as a fallback.
  const char * prefixes = std::getenv("AMENT_PREFIX_PATH");
  if (!prefixes) {return nullptr;}
  const std::string list(prefixes);
  size_t start = 0;
  while (start <= list.size()) {
    const size_t end = list.find(':', start);
    const std::string prefix = list.substr(
      start, end == std::string::npos ? std::string::npos : end - start);
    if (!prefix.empty()) {
      for (const std::string & candidate : {
        prefix + "/lib/libcan_tx_serializer.so",
        prefix + "/../can_tx_serializer/lib/libcan_tx_serializer.so"})
      {
        if (auto * lookup = lookup_in_library(candidate.c_str())) {
          return lookup;
        }
      }
    }
    if (end == std::string::npos) {break;}
    start = end + 1;
  }
  return nullptr;
}
#endif

}  // namespace

std::mutex * can_tx_publish_mutex() noexcept
{
#if defined(__unix__) || defined(__APPLE__)
  static std::mutex * const mutex = []() -> std::mutex * {
      const MutexLookup lookup = find_lookup();
      return lookup ? lookup() : nullptr;
    }();
  return mutex;
#else
  return nullptr;
#endif
}

}  // namespace detail
}  // namespace robstride_driver
