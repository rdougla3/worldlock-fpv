#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace ar_fpv::testing {

struct TestCase {
  std::string name;
  std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> tests;
  return tests;
}

struct Registrar {
  Registrar(const char* name, std::function<void()> fn) {
    registry().push_back(TestCase{name, std::move(fn)});
  }
};

inline int run_all() {
  int passed = 0;
  for (const auto& tc : registry()) {
    std::printf("[ RUN      ] %s\n", tc.name.c_str());
    try {
      tc.fn();
    } catch (const std::exception& e) {
      std::fprintf(stderr, "[  FAILED  ] %s: %s\n", tc.name.c_str(), e.what());
      return 1;
    }
    std::printf("[       OK ] %s\n", tc.name.c_str());
    ++passed;
  }
  std::printf("[==========] %d test(s) passed.\n", passed);
  return 0;
}

}  // namespace ar_fpv::testing

#define AR_FPV_TEST(name)                                                   \
  static void test_fn_##name();                                             \
  static ::ar_fpv::testing::Registrar reg_##name(#name, &test_fn_##name);   \
  static void test_fn_##name()

#define AR_EXPECT_TRUE(cond)                                                \
  do {                                                                      \
    if (!(cond)) {                                                          \
      char msg_[512];                                                       \
      std::snprintf(msg_, sizeof(msg_), "Assertion failed (%s:%d): %s",     \
                    __FILE__, __LINE__, #cond);                             \
      throw std::runtime_error(msg_);                                       \
    }                                                                       \
  } while (0)

#define AR_EXPECT_NEAR(a, b, tol)                                           \
  do {                                                                      \
    const double va_ = static_cast<double>(a);                              \
    const double vb_ = static_cast<double>(b);                              \
    if (std::fabs(va_ - vb_) > static_cast<double>(tol)) {                  \
      char msg_[512];                                                       \
      std::snprintf(msg_, sizeof(msg_),                                     \
                    "Near check failed (%s:%d): |%g - %g| > %g",            \
                    __FILE__, __LINE__, va_, vb_, static_cast<double>(tol));\
      throw std::runtime_error(msg_);                                       \
    }                                                                       \
  } while (0)
