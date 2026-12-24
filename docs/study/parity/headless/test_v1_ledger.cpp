// Render synthetic frames on the production transmitter. No receiver or channel.
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string_view>
#include <vector>

#include "gui/modem/streaming_encoder.hpp"
#include "ultra/logging.hpp"
#include "v1_ledger.hpp"

namespace {

using ultra::CodeRate;
using ultra::Modulation;
using ultra::gui::ModemEngine;
using Mode = ultra::protocol::WaveformMode;
namespace context = ultra::gui::tx_context;
namespace wire = ultra::protocol::v2;
using namespace std::literals;

constexpr char kSender[] = "VE2ABC";
constexpr char kPeer[] = "W1AW";

int accept(void*, const float*, std::size_t samples) noexcept {
    return samples != 0 ? 1 : 0;
}

int refuse(void*, const float*, std::size_t) noexcept {
    return 0;
}

constexpr V1Radio kRadio{nullptr, accept, nullptr};

bool repeatedMember(ModemEngine& tx, V1Ledger& ledger) {
    // A short message's serialized count differs from the compact session's three.
    const auto frame = wire::DataFrame::makeData(kSender, kPeer, 7, "WX").serialize();
    if (wire::parseHeader(frame).total_cw == 3) return false;
    for (const auto mod : {Modulation::MFSK16, Modulation::MFSK16_FAST}) {
        tx.crossConnectedWaveform(Mode::MC_DPSK, mod, CodeRate::R1_4, 3, 8, 1024);
        const auto audio = tx.transmit(frame);
        if (ledger.queue({nullptr, refuse, nullptr}, tx, audio, context::kFrame, true) ||
            !ledger.queue(kRadio, tx, audio, context::kFrame, true))
            return false;
    }
    if (ledger.keys != 2 || ledger.rows.size() != 2) return false;
    for (const auto& row : ledger.rows) {
        if (!row.compact || row.members != 1 || row.member != 0 || row.seq != 7 ||
            row.codewords != 3 || row.waveform != "MC-DPSK"sv || row.rate != "R1/4"sv ||
            row.info_bits != 56 * 8 || row.capacity_bytes != 52 || row.symbol_samples != 1024 ||
            row.coded_bits_per_symbol != 4)
            return false;
    }
    const auto& slow = ledger.rows[0];
    const auto& fast = ledger.rows[1];
    // Same 486 nominal information bits. FAST rounds its half length to whole bytes.
    return slow.key_down == 0 && fast.key_down == 1 && slow.modulation == "16FSK"sv &&
           fast.modulation == "16FSK-F"sv && slow.air_bits == 1944 && fast.air_bits == 976 &&
           slow.data_samples == 486 * 1024 && fast.data_samples == 244 * 1024 &&
           slow.raw_bps == 48000.0 / 1024 && fast.raw_bps == 48000.0 / 1024 * 486 / 244 &&
           fast.block_bps == 48000.0 * 448 / (244 * 1024);
}

bool crossedBurst(ModemEngine& tx, V1Ledger& ledger) {
    // A control key-down between DATA attempts cannot reuse the last DATA ledger.
    const float tone[] = {0.5F};
    if (!ledger.queue(kRadio, tx, tone, context::kToneAck, false)) return false;
    tx.crossConnectedWaveform(Mode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2, 4, 0, 0);
    // The burst declares eight codewords, overriding the initial four.
    std::vector<ultra::Bytes> frames;
    for (std::uint16_t seq = 7; seq <= 8; ++seq) {
        const auto data =
            wire::makeFixedDataFrame(kSender, kPeer, seq, ultra::Bytes{1, 2}, CodeRate::R1_2, 8);
        frames.push_back(data.serialize());
    }
    const auto audio = tx.transmitBurst(frames);
    if (!ledger.queue(kRadio, tx, audio, context::kBurst, true)) return false;
    if (ledger.keys != 4 || ledger.rows.size() != 4) return false;
    // Eight pilots leave 51 QPSK carriers. 5184 coded bits require 51 symbols
    // of 1024 samples plus the transmitter's 96-sample cyclic prefix.
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& row = ledger.rows[i + 2];
        if (row.key_down != 3 || row.member != i || row.members != 2 || row.seq != 7 + i ||
            row.waveform != "OFDM-CHIRP"sv || row.modulation != "QPSK"sv || row.rate != "R1/2"sv ||
            row.codewords != 8 || row.symbol_samples != 1120 || row.coded_bits_per_symbol != 118 ||
            row.air_bits != 5184 || row.info_bits != 2560 || row.capacity_bytes != 312 ||
            row.data_samples != 51 * 1120 || row.raw_bps != 48000.0 * 59 / 1120 ||
            row.block_bps != 48000.0 * 2560 / (51 * 1120))
            return false;
    }
    return true;
}

bool narrowBurst(ModemEngine& tx) {
    // Two frames of eight codewords, a 500 Hz burst. Three pilots of 21 carriers leave 18.
    // 5184 coded bits at 8PSK take 96 symbols of 2048 samples plus the 192-sample prefix.
    tx.crossConnectedWaveform(Mode::OFDM_NARROW, Modulation::QAM8, CodeRate::R2_3, 8, 0, 0);
    V1Ledger ledger;
    std::vector<ultra::Bytes> frames;
    for (std::uint16_t seq = 7; seq <= 8; ++seq)
        frames.push_back(
            wire::makeFixedDataFrame(kSender, kPeer, seq, ultra::Bytes{1, 2}, CodeRate::R2_3, 8)
                .serialize());
    const auto audio = tx.transmitBurst(frames);
    if (!ledger.queue(kRadio, tx, audio, context::kBurst, true) || ledger.rows.size() != 2)
        return false;
    for (const auto& row : ledger.rows) {
        if (row.members != 2 || row.waveform != "OFDM-NARROW"sv || row.modulation != "8PSK"sv ||
            row.rate != "R2/3"sv || row.codewords != 8 || row.symbol_samples != 2240 ||
            row.coded_bits_per_symbol != 63 || row.air_bits != 5184 || row.info_bits != 3456 ||
            row.capacity_bytes != 424 || row.data_samples != 96 * 2240 || row.raw_bps != 900.0)
            return false;
    }
    return true;
}

bool loneCoding(ModemEngine& tx, Mode mode, std::uint64_t data_samples) {
    // ModemEngine retains the session rate. Check its ledger against the
    // final rate from the production encoder on the same serialized frame.
    constexpr auto session = CodeRate::R3_4;
    constexpr auto mod = Modulation::QPSK;
    tx.crossConnectedWaveform(mode, mod, session, 8, 0, 0);
    ultra::gui::StreamingEncoder reference;
    reference.setMode(mode);
    reference.setOFDMConfig(tx.getConfig());
    reference.setDataMode(mod, session);
    reference.setOfdmCompactFrames(true);
    V1Ledger ledger;
    // R1/2 fits 312 bytes, R2/3 fits 424. All three share the pilot grid. At 500 Hz
    // the encoder keeps the session rate.
    const bool lowers = mode == Mode::OFDM_CHIRP;
    for (const int bytes : {312, 313, 425}) {
        const auto data = wire::makeFixedDataFrame(
            kSender, kPeer, 9, ultra::Bytes(static_cast<std::size_t>(bytes), 1), session, 8);
        const auto frame = data.serialize();
        for (bool single : {false, true}) {
            const int configured = single ? 4 : 8;
            tx.setFixedFrameCodewords(configured);
            reference.setFixedFrameCodewords(configured);
            const auto check =
                single ? reference.encodeFrame(frame) : reference.encodeBurstLight({frame});
            const auto audio = single ? tx.transmit(frame) : tx.transmitBurst({frame});
            if (check.empty() || tx.getDataCodeRate() != session ||
                tx.getFixedFrameCodewords() != configured ||
                !ledger.queue(kRadio, tx, audio, single ? context::kFrame : context::kBurst, true))
                return false;
            const auto& row = ledger.rows.back();
            const auto rate = reference.lastFrameCodeRate();
            if (row.rate != std::string_view(ultra::codeRateToString(rate)) || row.codewords != 8 ||
                row.capacity_bytes != wire::ofdmSessionPayloadCapacity(rate, 8) ||
                row.session_rate != "R3/4"sv || row.pad || row.data_samples != data_samples)
                return false;
        }
    }
    return ledger.rows.size() == 6 && ledger.rows[0].rate == (lowers ? "R1/2"sv : "R3/4"sv) &&
           ledger.rows[2].rate == (lowers ? "R2/3"sv : "R3/4"sv) && ledger.rows[4].rate == "R3/4"sv;
}

bool paddedRetry(ModemEngine& tx) {
    // A singleton retry after silence can acquire a second, addressed-away
    // DATA member. The descriptor commits both members to the session rate.
    constexpr auto session = CodeRate::R3_4;
    tx.crossConnectedWaveform(Mode::OFDM_CHIRP, Modulation::QPSK, session, 8, 0, 0);
    const auto payload = wire::makeFixedDataFrame(kSender, kPeer, 9, ultra::Bytes{1}, session, 8);
    const auto pad = wire::makeFixedDataFrame(kSender, wire::kOFDMBurstPadCallsign,
                                              wire::kOFDMBurstPadSeq, ultra::Bytes{1}, session, 8);
    const auto audio = tx.transmitBurst({payload.serialize(), pad.serialize()});
    V1Ledger ledger;
    if (!ledger.queue(kRadio, tx, audio, context::kBurst, true) || ledger.rows.size() != 2)
        return false;
    const auto& a = ledger.rows.front();
    const auto& b = ledger.rows.back();
    return a.compact && !a.pad && a.rate == "R3/4"sv && a.capacity_bytes == 472 && b.pad == 1 &&
           !b.compact && b.rate == "R3/4"sv && b.seq == wire::kOFDMBurstPadSeq &&
           b.capacity_bytes == 0 && b.info_bits == 8 * 60 * 8 && b.info_bits == a.info_bits &&
           b.raw_bps == a.raw_bps && b.data_samples == a.data_samples && b.block_bps == a.block_bps;
}

bool fullHeader(ModemEngine& tx) {
    // DATA_CONT uses the addressed header even with a connected peer.
    constexpr auto session = CodeRate::R3_4;
    tx.crossConnectedWaveform(Mode::OFDM_CHIRP, Modulation::QPSK, session, 8, 0, 0);
    auto data = wire::makeFixedDataFrame(kSender, kPeer, 10, ultra::Bytes{1}, session, 8);
    data.type = wire::FrameType::DATA_CONT;
    const auto audio = tx.transmitBurst({data.serialize()});
    V1Ledger ledger;
    if (!ledger.queue(kRadio, tx, audio, context::kBurst, true) || ledger.rows.size() != 1)
        return false;
    const auto& row = ledger.rows.front();
    return !row.compact && !row.pad && row.rate == "R3/4"sv && row.capacity_bytes == 480 - 19;
}

}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::NONE);
    ModemEngine tx;
    tx.setSynchronousMode(true);
    tx.setLocalCallsign(kSender);
    tx.joinConnectedSession(Mode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
    tx.setMcDpskSessionAddresses(wire::hashCallsign(kSender), wire::hashCallsign(kPeer));
    V1Ledger ledger;
    if (!repeatedMember(tx, ledger)) {
        std::fputs("v1 single DATA retry accounting failed\n", stderr);
        return 1;
    }
    if (!crossedBurst(tx, ledger)) {
        std::fputs("v1 burst DATA accounting after crossing failed\n", stderr);
        return 1;
    }
    if (!loneCoding(tx, Mode::OFDM_CHIRP, 51 * 1120) ||
        !loneCoding(tx, Mode::OFDM_NARROW, 144 * 2240)) {
        std::fputs("v1 lone DATA rate or header codeword accounting failed\n", stderr);
        return 1;
    }
    if (!paddedRetry(tx)) {
        std::fputs("v1 padded retry accounting failed\n", stderr);
        return 1;
    }
    if (!fullHeader(tx)) {
        std::fputs("v1 full header accounting failed\n", stderr);
        return 1;
    }
    if (!narrowBurst(tx)) {
        std::fputs("v1 500 Hz burst accounting failed\n", stderr);
        return 1;
    }
    return 0;
}
