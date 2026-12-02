#include "TestFramework.h"

#include <chrono>
#include <cstdio>
#include <exception>

namespace testing {

namespace {
int failuresInCurrentTest = 0;
}

std::vector<TestCase>& registry() {
	static std::vector<TestCase> tests;
	return tests;
}

void reportFailure(const char* file, int line, const std::string& message) {
	++failuresInCurrentTest;
	std::printf("    %s:%d: FAILED %s\n", file, line, message.c_str());
}

} // namespace testing

int main(int argc, char* argv[]) {
	using namespace testing;
	const std::string filter = argc > 1 ? argv[1] : "";
	int run = 0, failed = 0;
	const auto start = std::chrono::steady_clock::now();
	for (const TestCase& t : registry()) {
		if (!filter.empty() && t.name.find(filter) == std::string::npos) continue;
		++run;
		failuresInCurrentTest = 0;
		try {
			t.body();
		} catch (const AbortTest&) {
		} catch (const std::exception& e) {
			reportFailure(__FILE__, __LINE__, std::string("unexpected exception: ") + e.what());
		}
		if (failuresInCurrentTest) {
			++failed;
			std::printf("[FAIL] %s\n", t.name.c_str());
		} else {
			std::printf("[ ok ] %s\n", t.name.c_str());
		}
	}
	const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	std::printf("\n%d test(s), %d failed (%.2f s)\n", run, failed, seconds);
	if (run == 0) {
		std::printf("no tests matched '%s'\n", filter.c_str());
		return 1;
	}
	return failed ? 1 : 0;
}
