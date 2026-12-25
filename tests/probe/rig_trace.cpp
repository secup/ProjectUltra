// What Hamlib asks for each command and when, and what this computer's clock and loopback are worth.
#include <algorithm>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>
#include <hamlib/rig.h>
#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
using namespace ultra; using namespace ultra::rig;
void sleeps(const char* what) {
    std::vector<double> v; for (int i = 0; i < 100; ++i) v.push_back(msOf([] { std::this_thread::sleep_for(std::chrono::milliseconds(1)); }));
    std::ranges::sort(v); std::printf("1 ms sleep, %s: median %.1f, 90 %% %.1f, worst %.1f ms\n", what, v[50], v[90], v[99]);
    for (int w : {10, 50, 200, 400}) std::printf("  sleep %d: %.0f %.0f %.0f ms\n", w, msOf([w] { std::this_thread::sleep_for(std::chrono::milliseconds(w)); }), msOf([w] { std::this_thread::sleep_for(std::chrono::milliseconds(w)); }), msOf([w] { std::this_thread::sleep_for(std::chrono::milliseconds(w)); }));
}
int main() {
    std::printf("%s, %u processors\n", hamlib_version2, std::thread::hardware_concurrency());
    sleeps("at the start");
    FakeRigctld fake; Opened net(rigctldAt(fake.port())); if (!net) { std::printf("not opened: %s\n", net.error.c_str()); return 1; }
    auto a = fake.takeAsked(); std::printf("opening: %zu asked\n", a.size());
    const auto run = [&](const char* what, auto&& work) {
        (void)fake.takeAsked(); const auto t0 = Clock::now(); const double ms = msOf(work); const auto t1 = Clock::now(); const auto got = fake.takeAsked();
        std::printf("%-28s %6.1f ms, %zu asked:", what, ms, got.size());
        for (auto& g : got) std::printf(" %s@%.1f", g.line.c_str(), std::chrono::duration<double, std::milli>(g.at - t0).count());
        (void)t1; std::puts("");
    };
    for (int round = 0; round < 3; ++round) {
        run("key up", [&] { net.keying().set(true); }); run("release", [&] { net.keying().set(false); });
        fake.delay_ms = 50; run("key up, 50 ms", [&] { net.keying().set(true); }); run("release, 50 ms", [&] { net.keying().set(false); }); fake.delay_ms = 0;
        for (int d : {0, 50}) { fake.delay_ms = d; net.radio().tune(std::nullopt, round % 2 ? "USB" : "LSB"); run(d ? "mode, 50 ms" : "mode", [&] { net.keying().rest(); }); while (net.radio().state().busy) net.keying().rest(); fake.delay_ms = 0; }
        fake.silent = true; run("silent", [&] { net.keying().set(true); }); run("silent, connecting", [&] { net.keying().set(false); }); fake.silent = false; run("back", [&] { net.keying().set(false); });
        fake.dies_at_key = true; run("dies", [&] { net.keying().set(true); }); fake.dies_at_key = false; run("back", [&] { net.keying().set(false); });
        while (net.radio().state().busy) net.keying().rest();
    }
    sleeps("at the end");
}
