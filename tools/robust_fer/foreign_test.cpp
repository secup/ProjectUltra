// Real on-air controls for question 1. A hash twin is indistinguishable in a signature.
// It must trigger a reply even though the transmission was meant for someone else.
#include "robust_fer/foreign.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <stdexcept>

#include "robust_fer/foreign_sweep.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/traffic.hpp"
#include "sweep_common/stations.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {

namespace {

using Role = wire::SignatureKind;
constexpr const char* kTwin = "N15TJZU";  // W1AW's 24-bit twin (test_station_twin.cpp)

void require(bool ok, const char* error) {
    if (!ok) throw std::runtime_error(error);
}

StationReply trial(bool window, Role role, const char* address, std::uint8_t deaf) {
    const auto awaited = stationCall(kReceiver);
    Listening listening{
        .callsign = window ? kSender : kReceiver, .peer = std::nullopt, .fading = std::nullopt};
    if (window) listening.peer = awaited;
    const auto code =
        role == Role::Answer ? std::optional(wire::ControlCode::Bits224) : std::nullopt;
    const auto frame =
        tx::signatureTxFrame({role, wire::hashCallsign(stationCall(address)), deaf, code});
    if (!frame) throw std::runtime_error("invalid control signature");
    tx::TxJob job{};
    job.frames.push_back(*frame);
    const auto audio = tx::renderJob(job, sweep::kPeak, 0);
    const std::array signals{Transmission{audio, 10.0}};
    return listenTo(listening, signals, 1);
}

void check(bool window, Role role, const char* address, bool expected, std::uint8_t deaf = 3) {
    const auto reply = trial(window, role, address, deaf);
    require(reply.decoded == (expected ? 1U : 0U), "unexpected acceptance");
    require(reply.replied == expected, "unexpected signature reply");
    // No frame 3 follows the answer. The idle listener must also identify at timeout.
    const auto keys = window ? 1U : 2U;
    require(reply.keyed == (expected ? keys : 0U), "wrong key count including closing Ident");
    require(reply.work.chirps && reply.work.candidates && reply.work.reads,
            "missing station decoder work");
    require(reply.first.has_value() == expected, "wrong first live acceptance");
    if (reply.first) {
        const auto& first = *reply.first;
        const auto code = window ? std::optional(wire::ControlCode::Bits224) : std::nullopt;
        require(first.kind == role && first.station == wire::hashCallsign(stationCall(address)) &&
                    first.deaf_after_class == deaf && first.reply_code == code,
                "wrong decoded signature");
        require(!reply.work.signatures.empty(), "no signature reading for a decoded signature");
    }
}

// The two simulated callers send to the same third party. An idle listener
// can detect their common chirp without being invited to answer either call.
void checkSimultaneous() {
    auto both = drawForeign(ForeignKind::TwoCallers, 1);
    if (!both.other) throw std::runtime_error("missing second caller");
    both.listener.fading.reset();
    const auto first = trafficAudio(both.traffic);
    const auto second = trafficAudio(both.other->signature);
    const std::array signals{Transmission{first, 10.0}, Transmission{second, 10.0}};
    const auto reply = listenTo(both.listener, signals, 1);
    require(reply.work.chirps > 0 && reply.decoded == 0 && reply.keyed == 0,
            "simultaneous calls to another station should reach the listener without a reply");
}

}  // namespace

int foreignSelfTest() {
    checkStationReports();
    checkForeignSweep();
    checkTraffic();
    checkSimultaneous();
    const auto quiet = listenToNoise(1, 3);
    require(quiet.noise_s == 3 && quiet.decoded == 0 && quiet.keyed == 0,
            "three seconds of idle receiver noise after the input prefill");
    const auto twin = stationCall(kTwin);
    const auto wanted = stationCall(kReceiver);
    require(twin != wanted && wire::hashCallsign(twin) == wire::hashCallsign(wanted),
            "control must be a distinct station sharing the awaited hash");
    for (const bool window : {false, true}) {
        const Role role = window ? Role::Answer : Role::Call;
        check(window, role, kReceiver, true);
        check(window, role, kTwin, true);
        check(window, role, "K1ABC", false);
        check(window, window ? Role::Call : Role::Answer, kReceiver, false);
    }
    // The longest announced wait must leave room for the closing transmission too.
    check(false, Role::Call, kReceiver, true, 15);
    std::printf("targets %06X %06X\n", static_cast<unsigned>(wire::hashCallsign(wanted).value),
                static_cast<unsigned>(wire::hashCallsign(stationCall(kSender)).value));
    std::puts("foreign self-test passed");
    return 0;
}

}  // namespace ultra::robustfer
