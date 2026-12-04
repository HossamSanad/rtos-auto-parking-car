// Tiny assertion helpers for the scenarios.
#ifndef SIM_CHECK_H
#define SIM_CHECK_H

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace check {

inline int& failures() {
  static int n = 0;
  return n;
}

inline void expect(bool ok, const char* what, const char* file, int line) {
  std::printf("  [%s] %s\n", ok ? " ok " : "FAIL", what);
  if (!ok) {
    std::printf("         at %s:%d\n", file, line);
    ++failures();
  }
}

struct Scenario {
  const char* name;
  const char* summary;
  void (*fn)();
};

// Runs the scenario named on the command line. One scenario per process,
// because the sketch's global state cannot be reset.
inline int run(const Scenario* scenarios, int count, int argc, char** argv) {
  if (argc < 2) {
    for (int i = 0; i < count; ++i) std::printf("%s\n", scenarios[i].name);
    return 0;
  }
  for (int i = 0; i < count; ++i) {
    if (std::strcmp(argv[1], scenarios[i].name) != 0) continue;
    std::printf("== %s: %s\n", scenarios[i].name, scenarios[i].summary);
    scenarios[i].fn();
    std::printf("%s %s\n\n", failures() == 0 ? "PASS" : "FAIL",
                scenarios[i].name);
    std::fflush(stdout);
    std::_Exit(failures() == 0 ? 0 : 1);  // task threads are still parked
  }
  std::printf("unknown scenario %s\n", argv[1]);
  return 2;
}

}  // namespace check

#define EXPECT(condition) check::expect((condition), #condition, __FILE__, __LINE__)
#define EXPECT_MSG(condition, message) \
  check::expect((condition), (message), __FILE__, __LINE__)

#endif  // SIM_CHECK_H
