// The test runner's fixture (tests/runner/check_runner.cmake): two regular tests with an isolated
// one registered between them, so a shard's index counts the regular tests alone.

#include "check.hpp"

ULTRA_TEST(regularFirst) {}

ULTRA_ISOLATED_TEST(isolatedBetween) {}

ULTRA_TEST(regularSecond) {}
