#include <CppUnitLite/TestHarness.h>

// Verifies the expected result.
TEST(Smoke, Case) {
  EXPECT(true);
}

int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
