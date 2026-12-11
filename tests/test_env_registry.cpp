// N5 (docs/ARCHITECTURE_PLAN.md step 1): the environment-switch registry is the only list of the
// ULTRA_* variables the product reads. Every quoted "ULTRA_*" literal in src/ and include/ must
// have a row in kEnvSwitches, and every row must still be read; the table is sorted and unique, and
// nonDefaultEnvironment() reports exactly what is set.

#include <algorithm>
#include "ultra/env_registry.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#ifndef ULTRA_SOURCE_DIR
#error "ULTRA_SOURCE_DIR must be defined"
#endif

namespace fs = std::filesystem;
using namespace ultra::env;

static int g_failures = 0;
#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__);               \
            std::printf(__VA_ARGS__);                                      \
            std::printf("\n");                                             \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

static void setVar(const char* name, const char* value) {
#ifdef _WIN32
    _putenv_s(name, value);
#else
    setenv(name, value, 1);
#endif
}

static void unsetVar(const char* name) {
#ifdef _WIN32
    _putenv_s(name, "");  // removes it
#else
    unsetenv(name);
#endif
}

static std::set<std::string> namesReadInSources() {
    std::set<std::string> names;
    const std::regex literal("\"(ULTRA_[A-Z0-9_]+)\"");
    for (const char* sub : {"src", "include"}) {
        const fs::path root = fs::path(ULTRA_SOURCE_DIR) / sub;
        for (const auto& entry : fs::recursive_directory_iterator(root)) {
            if (!entry.is_regular_file()) continue;
            const auto ext = entry.path().extension().string();
            if (ext != ".cpp" && ext != ".hpp" && ext != ".h" && ext != ".mm") continue;
            if (entry.path().filename() == "env_registry.hpp") continue;
            std::ifstream in(entry.path(), std::ios::binary);
            std::stringstream ss;
            ss << in.rdbuf();
            const std::string text = ss.str();
            for (std::sregex_iterator it(text.begin(), text.end(), literal), end; it != end; ++it) {
                names.insert((*it)[1].str());
            }
        }
    }
    return names;
}

static void testRegistryMatchesSources() {
    const auto read = namesReadInSources();
    CHECK(read.size() > 20, "scan found only %zu names: wrong ULTRA_SOURCE_DIR?", read.size());
    std::set<std::string> registered;
    for (const auto& s : kEnvSwitches) registered.insert(s.name);
    for (const auto& n : read) {
        CHECK(registered.count(n) == 1,
              "%s is read in src/ or include/ but has no row in kEnvSwitches", n.c_str());
    }
    for (const auto& n : registered) {
        CHECK(read.count(n) == 1, "%s has a row in kEnvSwitches but nothing reads it", n.c_str());
    }
}

static void testTableSortedUniqueComplete() {
    std::string prev;
    for (const auto& s : kEnvSwitches) {
        CHECK(prev < s.name, "kEnvSwitches not sorted/unique at %s", s.name);
        CHECK(s.default_value != nullptr && s.default_value[0] != '\0', "%s: no default", s.name);
        CHECK(s.what != nullptr && s.what[0] != '\0', "%s: no description", s.name);
        CHECK(std::string(envClassName(s.cls)) != "?", "%s: no class", s.name);
        prev = s.name;
    }
    CHECK(findEnvSwitch("ULTRA_LOCK_RATE") != nullptr, "findEnvSwitch misses a row");
    CHECK(findEnvSwitch("ULTRA_NO_SUCH_SWITCH") == nullptr, "findEnvSwitch invents a row");
}

static void testNonDefaultEnvironment() {
    for (const auto& s : kEnvSwitches) unsetVar(s.name);
    CHECK(nonDefaultEnvironment().empty(), "an empty environment reports switches");
    CHECK(nonDefaultEnvironmentLine().empty(), "an empty environment gives a line");
    setVar("ULTRA_TX_TAIL_MS", "40");
    setVar("ULTRA_LOCK_RATE", "1");
    setVar("ULTRA_NOT_REGISTERED", "1");
    const auto set = nonDefaultEnvironment();
    CHECK(set.size() == 2, "expected 2 switches, got %zu", set.size());
    CHECK(nonDefaultEnvironmentLine() == "ULTRA_LOCK_RATE=1 ULTRA_TX_TAIL_MS=40",
          "line is '%s'", nonDefaultEnvironmentLine().c_str());
    unsetVar("ULTRA_TX_TAIL_MS");
    unsetVar("ULTRA_LOCK_RATE");
    unsetVar("ULTRA_NOT_REGISTERED");
}

static void testUnknownEnvironment() {
    setVar("ULTRA_NOT_REGISTERED", "1");
    setVar("ULTRA_FAST", "0");  // removed 2026-12-04: an operator may still set it
    setVar("ULTRA_LOCK_RATE", "1");
    setVar("ULTRA_SCENARIO_PAYLOAD_SEED", "7");
    const auto unknown = unknownEnvironment();
    auto has = [&](const char* n) {
        return std::find(unknown.begin(), unknown.end(), std::string(n)) != unknown.end();
    };
    CHECK(has("ULTRA_NOT_REGISTERED") && has("ULTRA_FAST"), "unknown names not reported (%zu found)",
          unknown.size());
    CHECK(!has("ULTRA_LOCK_RATE"), "a registered switch reported as unknown");
    CHECK(!has("ULTRA_SCENARIO_PAYLOAD_SEED"), "a tooling name reported as unknown");
    CHECK(std::is_sorted(unknown.begin(), unknown.end()), "unknown names not sorted");
    CHECK(unknownEnvironmentReport().find("ULTRA_FAST is not a switch") != std::string::npos,
          "the report does not name a removed switch");
    unsetVar("ULTRA_NOT_REGISTERED");
    unsetVar("ULTRA_FAST");
    unsetVar("ULTRA_LOCK_RATE");
    unsetVar("ULTRA_SCENARIO_PAYLOAD_SEED");
    CHECK(!has("x") && unknownEnvironment().empty() == (unknownEnvironmentReport().empty()),
          "report and list disagree");
}

int main() {
    testUnknownEnvironment();
    testRegistryMatchesSources();
    testTableSortedUniqueComplete();
    testNonDefaultEnvironment();
    if (g_failures == 0) std::printf("EnvRegistry: all checks passed (%zu switches)\n",
                                     std::size(kEnvSwitches));
    return g_failures == 0 ? 0 : 1;
}
