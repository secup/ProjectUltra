#pragma once

// The test harness: a test is a function registered with ULTRA_TEST; CHECK and CHECK_NEAR record
// failures and the run continues. One small header instead of a framework dependency.

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>

namespace ultra::test {

// One registered test. Registrations are static objects, so the list links them in place and
// registering allocates nothing (and cannot throw before main).
struct Case {
    const char* name;
    void (*run)();
    Case* next;
    bool isolated;  // ULTRA_ISOLATED_TEST: in the bare run and the isolated job, never a shard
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

// Which registered tests a run takes: all of them (the bare executable), the regular ones (ctest's
// module jobs, sharded or not) or the isolated ones (the module's isolated job).
enum class Select : unsigned char { All, Regular, Isolated };

// The tests `which` takes whose index among them is `shard` modulo `shards`: ctest runs a slow
// module's regular tests as shards in parallel (tests/CMakeLists.txt). The isolated tests are in
// no shard: each module's `<module>_isolated` job runs them alone with a bounded timeout, so a test
// that could hang (a reading that cannot end) fails in a minute and never holds a shard.
inline int run(Select which, int shard = 0, int shards = 1) {
    const Registry& all = registry();
    int count = 0;
    int index = 0;
    for (const Case* c = all.first; c != nullptr; c = c->next) {
        if ((which == Select::Regular && c->isolated) ||
            (which == Select::Isolated && !c->isolated))
            continue;
        if (index++ % shards != shard) continue;
        ++count;
        const int before = all.failures;
        c->run();
        std::printf("%s %s\n", all.failures == before ? "PASS" : "FAIL", c->name);
    }
    std::printf("%d tests, %d failures\n", count, all.failures);
    return all.failures == 0 ? 0 : 1;
}

// Whether the isolated tests registered are exactly `listed` (tests/CMakeLists.txt names each
// module's): every listed name registered once and as isolated, listed once, and no isolated test
// unlisted. So an isolated test cannot go missing, be made regular (and lose the job's timeout),
// be added unlisted or be swapped for another of the same count, and the registry itself is the
// truth: a test registered from a header or through another macro counts like any other.
// The names as main received them, so the check allocates nothing.
inline bool isolatedAre(std::span<char* const> listed) {
    const Registry& all = registry();
    bool exact = true;
    for (std::size_t i = 0; i < listed.size(); ++i) {
        int isolated = 0;
        int regular = 0;
        for (const Case* c = all.first; c != nullptr; c = c->next)
            if (std::string_view(listed[i]) == c->name) ++(c->isolated ? isolated : regular);
        bool repeated = false;
        for (std::size_t j = 0; j < i; ++j)
            repeated = repeated || std::string_view(listed[j]) == std::string_view(listed[i]);
        if (isolated != 1 || regular != 0 || repeated) {
            std::fprintf(stderr, "listed isolated test %s: registered %d isolated, %d regular%s\n",
                         listed[i], isolated, regular, repeated ? ", listed twice" : "");
            exact = false;
        }
    }
    for (const Case* c = all.first; c != nullptr; c = c->next) {
        bool named = false;
        for (const char* name : listed)
            named = named || std::string_view(name) == c->name;
        if (c->isolated && !named) {
            std::fprintf(stderr, "isolated test %s is not listed in tests/CMakeLists.txt\n",
                         c->name);
            exact = false;
        }
    }
    return exact;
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

// A test that runs in its module's isolated job (Select::Isolated) and the bare run, never in a
// shard.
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
