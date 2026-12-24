#pragma once

// Private to the frozen station and its isolated transmitter fixture.
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "protocol/ofdm_data_frame.hpp"
#include "ultra/airtime.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "v1_adapter.hpp"

struct V1Ledger {
    std::size_t keys = 0;
    std::vector<V1Data> rows;

    // Synchronous StationCore calls immediately after rendering. Protocol
    // locks can be held here. Read only the modem, never the protocol.
    bool queue(const V1Radio& radio, const ultra::gui::ModemEngine& modem,
               std::span<const float> audio, std::string_view context, bool data) {
        if (!radio.queue(radio.context, audio.data(), audio.size())) return false;
        const auto key = keys++;
        if (!data) return true;
        const auto frames = modem.lastTxLedgerForTesting();
        const bool single = context == ultra::gui::tx_context::kFrame;
        if (frames.empty() || (single && frames.size() != 1) ||
            (!single && context != ultra::gui::tx_context::kBurst))
            return false;

        for (std::size_t i = 0; i < frames.size(); ++i) {
            V1Data row{};
            row.key_down = key;
            row.members = frames.size();
            row.member = i;
            const auto header = ultra::protocol::v2::parseHeader(frames[i]);
            if (!header.valid || !ultra::protocol::v2::isDataFrame(header.type) ||
                !geometry(modem, single, frames[i], header, row))
                return false;
            row.seq = header.seq;
            rows.push_back(row);
        }
        return true;
    }

   private:
    // Information bits per 648 coded ones. v1 sizes an OFDM frame at a rate without a code as
    // R1/2, and the compact MC-DPSK frame at any rate's own fraction.
    static std::uint64_t blockBits(ultra::protocol::WaveformMode mode, ultra::CodeRate rate) {
        if (mode == ultra::protocol::WaveformMode::MC_DPSK) {
            if (rate == ultra::CodeRate::R1_3) return 648 / 3;
            if (rate == ultra::CodeRate::R7_8) return 648 / 8 * 7;
        }
        return ultra::protocol::v2::getInfoBitsForRate(rate);
    }

    // The connected station installs compact frames for each session. A lone
    // compact OFDM member has no descriptor. The encoder restores its session
    // setting before returning, so ask the same grid and fit predicates which
    // code the serialized frame carries. Both queue contexts can send one. The
    // encoder lowers the rate on the wide band only.
    static ultra::CodeRate codedRate(const ultra::gui::ModemEngine& modem,
                                     const ultra::Bytes& frame, const V1Data& row) {
        const auto session = modem.getDataCodeRate();
        if (row.members == 1 &&
            modem.getWaveformMode() == ultra::protocol::WaveformMode::OFDM_CHIRP) {
            for (auto rate : ultra::ofdm_link_adaptation::sameGridLowerRates(
                     modem.getDataModulation(), session)) {
                if (ultra::protocol::ofdm_frame::fits(frame, rate, static_cast<int>(row.codewords)))
                    return rate;
            }
        }
        return session;
    }

    static bool geometry(const ultra::gui::ModemEngine& modem, bool single,
                         const ultra::Bytes& frame, const ultra::protocol::v2::HeaderInfo& header,
                         V1Data& row) {
        using namespace ultra;
        using Mode = protocol::WaveformMode;
        namespace wire = protocol::v2;
        const auto mode = modem.getWaveformMode();
        const auto mod = modem.getDataModulation();
        auto rate = modem.getDataCodeRate();
        // The single-frame plan can override controls. It stays stale
        // through bursts, which use the connected profile directly.
        if (single && modem.lastTxPlanForTesting() != std::pair{mode, mod}) return false;
        // A standalone OFDM frame overrides the encoder's count locally.
        // The burst path commits it, and compact MC uses the rebuilt count.
        const int cw = header.total_cw;
        if ((!single || !protocol::isOFDMMode(mode)) && cw != modem.getFixedFrameCodewords())
            return false;
        // Not the rate: a caller that takes noise for its tone answer enters the session the false
        // word names, and v1 transmits the two rates its table lacks (R1/3 and R7/8) like any.
        if (!wire::isWireModulation(mod) || cw != wire::sanitizeFixedFrameCodewords(cw))
            return false;
        row.waveform = protocol::waveformModeToString(mode);
        row.modulation = modulationToString(mod);
        row.session_rate = codeRateToString(rate);
        row.codewords = static_cast<std::uint32_t>(cw);
        if (protocol::isOFDMMode(mode)) {
            row.pad = wire::isOFDMBurstPadHeader(header) ? 1U : 0U;
            row.compact = header.type == wire::FrameType::DATA && !row.pad ? 1U : 0U;
            if (row.compact) rate = codedRate(modem, frame, row);
            if (!coherent(modem, rate, row)) return false;
        } else if (mode == Mode::MC_DPSK) {
            row.compact = 1;
            if (!compact(modem, row)) return false;
        } else {
            return false;
        }
        row.rate = codeRateToString(rate);
        if (!row.data_samples || (!row.capacity_bytes && !row.pad) || !row.air_bits) return false;
        // Raw assumes every carrier carries data. Scale nominal information
        // by actual coded length, including any shortening at this rung.
        const double nominal = static_cast<double>(blockBits(mode, rate) * row.codewords);
        const double clock = airtime::kSampleRateHz;
        row.raw_bps = clock * static_cast<double>(row.coded_bits_per_symbol) * nominal /
                      static_cast<double>(row.symbol_samples * row.air_bits);
        row.block_bps =
            clock * static_cast<double>(row.info_bits) / static_cast<double>(row.data_samples);
        return true;
    }

    static bool coherent(const ultra::gui::ModemEngine& modem, ultra::CodeRate rate, V1Data& row) {
        namespace air = ultra::airtime;
        namespace wire = ultra::protocol::v2;
        const auto& cfg = modem.getConfig();
        const auto mod = modem.getDataModulation();
        const int cw = static_cast<int>(row.codewords);
        const bool narrow = modem.getWaveformMode() == ultra::protocol::WaveformMode::OFDM_NARROW;
        const air::FrameShape shape{narrow ? air::Waveform::OfdmNarrow : air::Waveform::OfdmWide,
                                    mod, rate, cw};
        const auto preset = narrow ? ultra::presets::narrowbandOFDM() : ultra::presets::balanced();
        row.symbol_samples = air::ofdmSymbolSamples(shape.waveform);
        if (cfg.getSymbolDuration() != row.symbol_samples ||
            cfg.num_carriers != preset.num_carriers)
            return false;
        row.coded_bits_per_symbol = cfg.num_carriers * ultra::getBitsPerSymbol(mod);
        row.air_bits = row.codewords * wire::LDPC_CODEWORD_BYTES * 8;
        row.info_bits = wire::ofdmFixedFrameInfoBytes(rate, cw) * 8;
        if (!row.pad)
            row.capacity_bytes = row.compact ? wire::ofdmSessionPayloadCapacity(rate, cw)
                                             : wire::getFixedFramePayloadCapacity(rate, cw);
        // Each OFDM frame starts with a pair of training symbols.
        row.data_samples = air::frameSamples(shape) - 2 * row.symbol_samples;
        return true;
    }

    static bool compact(const ultra::gui::ModemEngine& modem, V1Data& row) {
        namespace air = ultra::airtime;
        namespace frame = ultra::protocol::mcdpsk_frame;
        const auto mod = modem.getDataModulation();
        const auto rate = modem.getDataCodeRate();
        const int cw = static_cast<int>(row.codewords);
        auto cfg = modem.mcDpskConfig();
        if (cfg.num_carriers <= 0 || cfg.samples_per_symbol <= 0 || !frame::carries(cw, rate, mod))
            return false;
        cfg.setModulation(mod);
        row.symbol_samples = static_cast<std::uint64_t>(cfg.samples_per_symbol);
        row.coded_bits_per_symbol = static_cast<std::uint64_t>(cfg.bitsPerSymbolTime());
        row.air_bits = static_cast<std::uint64_t>(frame::airBitsFor(cw, mod));
        row.info_bits = frame::infoBytesFor(cw, rate) * 8;
        row.capacity_bytes = frame::payloadCapacity(cw, rate);
        row.data_samples = air::frameSamples(
            {air::Waveform::McDpsk, mod, rate, cw, cfg.num_carriers, cfg.samples_per_symbol});
        return true;
    }
};
