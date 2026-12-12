// INV-TX-FILTER-001 (ARCHITECTURE_PLAN B6, Layer 1 slice 5): the operator's TX bandpass setting
// (ModemEngine::setFilterConfig, the settings window's thread) is changed while another thread keys a
// frame (postProcessTx). Until 2026-12-12 the setter replaced the filter the transmitting thread was
// running (a freed filter under process()) and wrote its config unlocked. Now a transmission copies the
// published design and filters from silence:
//   1. the filter is in the path (on and off give different audio, the same length);
//   2. a frame comes out the same whatever was keyed before it (no filter state crosses);
//   3. frames keyed while the setting changes every 200 us all come out at the frame's length, finite.
// Run it under a sanitizer for a deterministic report of the old race (-fsanitize=thread/address).

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {
FilterConfig filterOn(int taps) {
    FilterConfig f;
    f.enabled = true;
    f.center_freq = 1500.0f;
    f.bandwidth = 2400.0f;
    f.taps = taps;
    return f;
}
bool allFinite(const std::vector<float>& v) {
    for (float s : v) if (!std::isfinite(s)) return false;
    return true;
}
}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    int failures = 0;
    auto check = [&](bool ok, const char* what) {
        std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
        if (!ok) ++failures;
    };
    const Bytes ack = v2::ConnectFrame::makeConnectAck(
                          "BRAVO", "ALPHA", static_cast<uint8_t>(protocol::WaveformMode::OFDM_CHIRP),
                          Modulation::QPSK, CodeRate::R1_2, 20.0f, 0.1f, 4)
                          .serialize();
    const Bytes other = v2::ConnectFrame::makeConnectAck(
                            "ALPHA", "BRAVO", static_cast<uint8_t>(protocol::WaveformMode::OFDM_CHIRP),
                            Modulation::QAM16, CodeRate::R3_4, 25.0f, 0.2f, 2)
                            .serialize();
    ModemEngine modem;
    modem.setLogPrefix("TXF");
    modem.setNarrowbandControl(false);

    const std::vector<float> plain = modem.transmit(ack);
    modem.setFilterConfig(filterOn(101));
    const std::vector<float> first = modem.transmit(ack);
    (void)modem.transmit(other);
    const std::vector<float> again = modem.transmit(ack);
    double diff_on_off = 0.0;
    for (size_t i = 0; i < std::min(plain.size(), first.size()); ++i) {
        diff_on_off = std::max(diff_on_off, std::abs(double(plain[i]) - double(first[i])));
    }
    check(first.size() == plain.size() && diff_on_off > 1e-3,
          "the TX filter is in the path: on and off differ, at one length");
    check(first == again, "a frame comes out the same whatever was keyed before it");

    constexpr int kIterations = 200;
    constexpr int kMinIterations = 3;
    constexpr auto kBudget = std::chrono::seconds(20);
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    int keyed = 0;
    std::thread keyer([&] {
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < kIterations; ++i) {
            if (i >= kMinIterations && std::chrono::steady_clock::now() - start > kBudget) break;
            const auto out = modem.transmit(ack);
            if (out.size() != plain.size() || !allFinite(out)) bad.fetch_add(1);
            ++keyed;
        }
        stop.store(true);
    });
    std::thread operator_thread([&] {
        int i = 0;
        while (!stop.load()) {
            ++i;
            FilterConfig f = filterOn((i & 2) ? 201 : 101);
            f.enabled = (i & 1) != 0;
            modem.setFilterConfig(f);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    });
    keyer.join();
    operator_thread.join();
    std::printf("%d CONNECT_ACKs keyed while the TX filter setting changes every 200 us: %d bad\n",
                keyed, bad.load());
    check(bad.load() == 0, "every frame keyed during the changes is whole and finite");
    return failures == 0 ? 0 : 1;
}
