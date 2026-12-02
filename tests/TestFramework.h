/**
 * @file TestFramework.h
 * A deliberately tiny unit-test harness (no external dependencies).
 *
 *   TEST(Suite, Name) { CHECK(x); CHECK_NEAR(a, b, tol); REQUIRE(ptr); }
 *
 * Run all:      build/release/run_tests        (or: ctest --preset release)
 * Filter:       build/release/run_tests Integrators     (substring of "Suite.Name")
 */
#ifndef FABRIC_TEST_FRAMEWORK_H
#define FABRIC_TEST_FRAMEWORK_H

#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace testing {

struct TestCase {
	std::string name;
	std::function<void()> body;
};

std::vector<TestCase>& registry();

struct Registrar {
	Registrar(const char* suite, const char* name, std::function<void()> body) {
		registry().push_back({std::string(suite) + "." + name, std::move(body)});
	}
};

/// Thrown by REQUIRE to abort the current test.
struct AbortTest {};

void reportFailure(const char* file, int line, const std::string& message);

template <typename A, typename B>
std::string describe(const char* expr, const A& a, const B& b) {
	std::ostringstream s;
	s.precision(10);
	s << expr << "  (" << a << " vs " << b << ")";
	return s.str();
}

} // namespace testing

#define TEST_CONCAT2(a, b) a##b
#define TEST_CONCAT(a, b) TEST_CONCAT2(a, b)

#define TEST(suite, name)                                                                                       \
	static void TEST_CONCAT(test_##suite##_##name, _body)();                                                    \
	static ::testing::Registrar TEST_CONCAT(test_##suite##_##name, _reg)(#suite, #name,                        \
	                                                                     &TEST_CONCAT(test_##suite##_##name, _body)); \
	static void TEST_CONCAT(test_##suite##_##name, _body)()

#define CHECK(cond)                                                                    \
	do {                                                                               \
		if (!(cond)) ::testing::reportFailure(__FILE__, __LINE__, "CHECK(" #cond ")"); \
	} while (0)

#define REQUIRE(cond)                                                                    \
	do {                                                                                 \
		if (!(cond)) {                                                                   \
			::testing::reportFailure(__FILE__, __LINE__, "REQUIRE(" #cond ")");          \
			throw ::testing::AbortTest{};                                                \
		}                                                                                \
	} while (0)

/* CHECK_EQ copies its operands: (a) may refer into a temporary. */
#define CHECK_EQ(a, b)                                                                                     \
	do {                                                                                                   \
		const auto check_a_ = (a);                                                                        \
		const auto check_b_ = (b);                                                                        \
		if (!(check_a_ == check_b_))                                                                       \
			::testing::reportFailure(__FILE__, __LINE__, ::testing::describe("CHECK_EQ(" #a ", " #b ")", check_a_, check_b_)); \
	} while (0)

#define CHECK_NEAR(a, b, tol)                                                                                       \
	do {                                                                                                            \
		const double check_a_ = double(a), check_b_ = double(b);                                                    \
		if (!(std::abs(check_a_ - check_b_) <= double(tol)))                                                        \
			::testing::reportFailure(__FILE__, __LINE__,                                                            \
			                         ::testing::describe("CHECK_NEAR(" #a ", " #b ", " #tol ")", check_a_, check_b_)); \
	} while (0)

#define CHECK_VEC_NEAR(a, b, tol)           \
	do {                                    \
		const auto va_ = (a);               \
		const auto vb_ = (b);               \
		CHECK_NEAR(va_.x, vb_.x, tol);      \
		CHECK_NEAR(va_.y, vb_.y, tol);      \
		CHECK_NEAR(va_.z, vb_.z, tol);      \
	} while (0)

#endif
