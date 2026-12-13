#pragma once

// The test harness: a test is a function registered with ULTRA_TEST; CHECK and CHECK_NEAR record
// failures and the run continues. One small header instead of a framework dependency.

#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>

namespace ultra::test {

// One registered test. Registrations are static objects, so the list links them in place and
// registering allocates nothing (and cannot throw before main).
struct Case {
    const char* name;
    void (*run)();
    Case* next;
    bool isolated;  // ULTRA_ISOLATED_TEST: never in runAll's set, only in runIsolated's
};

struct Registry {
    Case* first = nullptr;
    Case* last = nullptr;
    int failures = 0;
};

inline Registry& registry() {
    static Registry all;
    return all;
}

class Registration {
   public:
    Registration(const char* name, void (*run)(), bool isolated = false) noexcept
        : entry_{name, run, nullptr, isolated} {
        Registry& all = registry();
        (all.last != nullptr ? all.last->next : all.first) = &entry_;
        all.last = &entry_;
    }
    Registration(const Registration&) = delete;
    Registration& operator=(const Registration&) = delete;

   private:
    Case entry_;
};

inline void fail(const char* file, int line, const std::string& what) {
    ++registry().failures;
    std::fprintf(stderr, "%s:%d: FAILED: %s\n", file, line, what.c_str());
}

// Runs the registered tests whose index is `shard` modulo `shards` (all of them by default):
// ctest runs a slow module's shards in parallel (tests/CMakeLists.txt). Isolated tests are not
// among them, sharded or not.
inline int runAll(int shard = 0, int shards = 1) {
    const Registry& all = registry();
    int count = 0;
    int index = 0;
    for (const Case* c = all.first; c != nullptr; c = c->next) {
        if (c->isolated) continue;
        if (index++ % shards != shard) continue;
        ++count;
        const int before = all.failures;
        c->run();
        std::printf("%s %s\n", all.failures == before ? "PASS" : "FAIL", c->name);
    }
    std::printf("%d tests, %d failures\n", count, all.failures);
    return all.failures == 0 ? 0 : 1;
}

// The isolated tests alone: every module's `<module>_isolated` ctest job, with a bounded timeout,
// so a test that could hang (a reading that cannot end) fails in a minute and never holds a
// shard. None registered passes.
inline int runIsolated() {
    const Registry& all = registry();
    int count = 0;
    for (const Case* c = all.first; c != nullptr; c = c->next) {
        if (!c->isolated) continue;
        ++count;
        const int before = all.failures;
        c->run();
        std::printf("%s %s\n", all.failures == before ? "PASS" : "FAIL", c->name);
    }
    std::printf("%d tests, %d failures\n", count, all.failures);
    return all.failures == 0 ? 0 : 1;
}

// The tests named `name` alone, isolated or not; none found fails, so a misspelt name cannot
// pass.
inline int runNamed(std::string_view name) {
    const Registry& all = registry();
    int count = 0;
    for (const Case* c = all.first; c != nullptr; c = c->next) {
        if (name != c->name) continue;
        ++count;
        const int before = all.failures;
        c->run();
        std::printf("%s %s\n", all.failures == before ? "PASS" : "FAIL", c->name);
    }
    std::printf("%d tests, %d failures\n", count, all.failures);
    return count > 0 && all.failures == 0 ? 0 : 1;
}

}  // namespace ultra::test

#define ULTRA_TEST(name)                                                       \
    static void name();                                                        \
    static const ::ultra::test::Registration name##_registration(#name, name); \
    static void name()

// A test that runs only in its module's isolated job (runIsolated), never in a shard.
#define ULTRA_ISOLATED_TEST(name)                                                    \
    static void name();                                                              \
    static const ::ultra::test::Registration name##_registration(#name, name, true); \
    static void name()

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) ::ultra::test::fail(__FILE__, __LINE__, #condition); \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                                \
    do {                                                                                       \
        const double ultra_actual = static_cast<double>(actual);                               \
        const double ultra_expected = static_cast<double>(expected);                           \
        if (!(std::fabs(ultra_actual - ultra_expected) <= static_cast<double>(tolerance)))     \
            ::ultra::test::fail(__FILE__, __LINE__,                                            \
                                #actual " = " + std::to_string(ultra_actual) + ", expected " + \
                                    std::to_string(ultra_expected));                           \
    } while (0)
