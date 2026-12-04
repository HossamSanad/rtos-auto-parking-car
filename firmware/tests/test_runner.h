// Minimal assert-based test runner. No external dependencies.
#ifndef CAR_TESTS_TEST_RUNNER_H
#define CAR_TESTS_TEST_RUNNER_H

#include <cstdio>
#include <vector>

namespace test {

struct Case {
  const char* name;
  void (*fn)();
};

inline std::vector<Case>& cases() {
  static std::vector<Case> all;
  return all;
}

inline int& failures() {
  static int count = 0;
  return count;
}

struct Registrar {
  Registrar(const char* name, void (*fn)()) { cases().push_back({name, fn}); }
};

inline int runAll() {
  int failedCases = 0;
  for (const Case& c : cases()) {
    const int before = failures();
    c.fn();
    const bool ok = failures() == before;
    std::printf("[%s] %s\n", ok ? " ok " : "FAIL", c.name);
    if (!ok) ++failedCases;
  }
  std::printf("\n%zu test cases, %d failed\n", cases().size(), failedCases);
  return failedCases == 0 ? 0 : 1;
}

}  // namespace test

#define TEST(name)                                            \
  static void name();                                         \
  static const test::Registrar registrar_##name(#name, name); \
  static void name()

#define CHECK(condition)                                               \
  do {                                                                 \
    if (!(condition)) {                                                \
      ++test::failures();                                              \
      std::printf("  %s:%d: CHECK(%s) failed\n", __FILE__, __LINE__,   \
                  #condition);                                         \
    }                                                                  \
  } while (0)

#define CHECK_EQ(actual, expected)                                         \
  do {                                                                     \
    const long long a_ = static_cast<long long>(actual);                   \
    const long long e_ = static_cast<long long>(expected);                 \
    if (a_ != e_) {                                                        \
      ++test::failures();                                                  \
      std::printf("  %s:%d: %s == %lld, expected %lld\n", __FILE__,        \
                  __LINE__, #actual, a_, e_);                              \
    }                                                                      \
  } while (0)

#endif  // CAR_TESTS_TEST_RUNNER_H
