#pragma once

#include "ota_channel_core/models.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <string_view>
#include <memory>
#include <string>
#include <vector>

namespace ultra::ota_channel_core {

struct SessionConfig {
    std::string session_id;
    std::string display_name;
    ChannelType default_channel_model = ChannelType::PASSTHROUGH;
    float default_snr_db = 20.0f;
    uint64_t seed = 42;
    size_t station_cap = 16;
    bool is_lobby = false;
    uint32_t sample_rate = kDefaultSampleRate;
    std::shared_ptr<const std::vector<float>> real_hf_loop_noise;
    // Every (sender, receiver) pair is its own PATH (pathConfig): the sender's ALC/PA, the path
    // loss over time, its own fading realisation, then the frequency and clock offset between the
    // two radios. A receiver hears the sum of its paths plus its own noise floor, through its IF
    // filter and audio level. Offsets come from each station's own radio:
    //
    // Per-STATION dial error (station id -> Hz): the station's oscillator against the channel's
    // nominal frequency, on its transmitter and its receiver alike (one dial, no RIT/XIT).
    // Station j hears station i at dial_hz[i] - dial_hz[j]. For two radios whose dials differ by
    // D: {A: +D/2, B: -D/2} (B hears A at +D, A hears B at -D); a third station at dial e hears
    // them at D/2 - e and -D/2 - e. Absent = 0 Hz.
    std::map<std::string, float> dial_hz;
    // Per-RECEIVER extra offset (station id -> Hz): added to everything that station hears, on
    // top of the dials - a receive-only offset (RIT / clarifier, an SDR's own clock). The
    // pre-2026-12-07 per-receiver model, exact for two stations: {B: +D, A: -D}. Absent = 0 Hz.
    std::map<std::string, float> rx_cfo_hz;
    // The dial offset over channel time (ChannelConfig::cfo_profile): station i's dial moves by
    // dial_profile_scale[i] x the profile (a rig warming up, a retune; {A: +0.5, B: -0.5} for the
    // two ends of one link), added to dial_hz. rx_cfo_profile_scale is the per-receiver form
    // (each receiver hears the profile times its scale, replacing its rx_cfo_hz; +1 / -1 for the
    // two ends of one link). Absent = 0.
    std::vector<CfoProfilePoint> cfo_profile;
    std::map<std::string, float> dial_profile_scale;
    std::map<std::string, float> rx_cfo_profile_scale;
    // Per-STATION sample-clock error (station id -> ppm): station j hears station i's stream at
    // clock_ppm[i] - clock_ppm[j] (sender soundcard clock minus the receiver's). Absent = 0.
    std::map<std::string, float> clock_ppm;
    // Per-RECEIVER extra clock offset (station id -> ppm), added on top: the pre-2026-12-07
    // per-receiver model, exact for two stations whose clocks differ by D: {B: +D, A: -D}.
    std::map<std::string, float> rx_clock_ppm;
    // The sending radios' ALC/PA (one radio model for every sender; disabled = none).
    TxPaConfig tx_pa;
    // Every receiving radio's IF filter passband (Hz); high <= low = none.
    float rx_filter_low_hz = 0.0f;
    float rx_filter_high_hz = 0.0f;
    // Every receiving station's audio level (dB, 0 = the sender's transmit level).
    float rx_gain_db = 0.0f;
    // The path's SNR over time, both directions (empty = default_snr_db for good). The noise
    // floor stays at default_snr_db's level; set default_snr_db to the profile's maximum.
    std::vector<SnrProfilePoint> snr_profile;
    // Per-SENDER level (station id -> dB, 0 = the lobby SNR): a station farther away, or on lower
    // power, arrives that much weaker on every path it transmits (its path SNR = the lobby's + this),
    // the noise floors unchanged. Applied as the path's SNR profile (snr_profile shifted by it, or a
    // constant one). Absent = 0. A third caller heard 10 dB under the peer is {CHARLIE: -10}.
    std::map<std::string, float> tx_level_db;
    // Every station is a half-duplex radio: its receiver is deaf while its own transmitter is
    // keyed. Stations stream their audio continuously (zeros when idle), so the PTT is read from
    // the content the way the modem keys it: down ptt_lead_ms before its first non-zero sample
    // (the TX lead-in silence), up ptt_tail_ms after its last (the TX tail), then tr_recovery_ms
    // more of deafness (T/R relay + receiver recovery; rigs 5-30 ms, IC-7300 ~15, FT-891 ~20).
    // Defaults = ModemEngine's TX guards (kDefaultTxLeadInMs / kDefaultTxTailMs). The medium still
    // carries every signal; only the keyed station's receive is blanked. false = full-duplex
    // stations (a keyed station still hears its peer; no real radio does), for A/B only.
    bool half_duplex_radios = true;
    float ptt_lead_ms = 150.0f;
    float ptt_tail_ms = 50.0f;
    float tr_recovery_ms = 20.0f;
    // VOX keying (vox_attack_ms > 0): the radio keys on the transmitted audio, not on a PTT line.
    // A transmission that starts after silence loses its first vox_attack_ms (the VOX has not keyed
    // the transmitter yet, so that audio never reaches the air), and the transmitter stays keyed -
    // its receiver deaf - vox_hang_ms after the last audio (the VOX delay), then tr_recovery_ms.
    // Audio inside the hang keeps the transmitter keyed with no new attack. ptt_lead_ms and
    // ptt_tail_ms (the modem's PTT guards) do not apply: there is no PTT line.
    float vox_attack_ms = 0.0f;  // 0 = PTT keying
    float vox_hang_ms = 0.0f;
    bool voxKeying() const { return vox_attack_ms > 0.0f; }

    ChannelConfig channelConfig() const {
        return {.type = default_channel_model,
                .snr_db = default_snr_db,
                .seed = seed,
                .sample_rate = sample_rate,
                .real_hf_loop_noise = real_hf_loop_noise};
    }

    // The path from `source_id` to `receiver_id` (ChannelConfig carries the receiver's IF filter
    // and audio level too; createPathChannelModel leaves them to the receiver's own chain). A
    // source named in no per-station map (an injected signal) sits at dial 0 and clock 0.
    ChannelConfig pathConfig(std::string_view source_id, std::string_view receiver_id) const {
        const auto lookup = [](const std::map<std::string, float>& map, std::string_view id) {
            const auto it = map.find(std::string(id));
            return it != map.end() ? it->second : 0.0f;
        };
        ChannelConfig c = channelConfig();
        // The receiver's own extra offset: rx_cfo_hz, or (a profile and a scale given) the
        // profile times rx_cfo_profile_scale, which replaces it.
        float static_hz = lookup(rx_cfo_hz, receiver_id);
        float profile_scale = 0.0f;
        if (!cfo_profile.empty()) {
            const float rx_scale = lookup(rx_cfo_profile_scale, receiver_id);
            if (rx_scale != 0.0f) {
                profile_scale = rx_scale;
                static_hz = 0.0f;
            }
            profile_scale += lookup(dial_profile_scale, source_id) -
                             lookup(dial_profile_scale, receiver_id);
        }
        static_hz += lookup(dial_hz, source_id) - lookup(dial_hz, receiver_id);
        c.cfo_hz = static_hz;
        if (profile_scale != 0.0f) {
            c.cfo_profile = cfo_profile;
            for (auto& point : c.cfo_profile) point.hz = static_hz + point.hz * profile_scale;
        }
        c.clock_ppm = lookup(rx_clock_ppm, receiver_id) +
                      (lookup(clock_ppm, source_id) - lookup(clock_ppm, receiver_id));
        c.tx_pa = tx_pa;
        c.rx_filter_low_hz = rx_filter_low_hz;
        c.rx_filter_high_hz = rx_filter_high_hz;
        c.rx_gain_db = rx_gain_db;
        c.snr_profile = snr_profile;
        if (const float level_db = lookup(tx_level_db, source_id); level_db != 0.0f) {
            if (c.snr_profile.empty()) c.snr_profile = {{0.0, default_snr_db}};
            for (auto& point : c.snr_profile) point.snr_db += level_db;
        }
        return c;
    }

    // What `receiver_id` hears from a source at dial 0 and clock 0 (the per-receiver terms only).
    ChannelConfig channelConfigFor(std::string_view receiver_id) const {
        return pathConfig({}, receiver_id);
    }

    // The station whose path to `receiver_id` carries the receiver's noise floor (SessionContext):
    // the first other station named in a per-station map, else none (every source then shares
    // the receiver's per-receiver terms).
    std::string noisePathSourceFor(std::string_view receiver_id) const {
        std::string best;
        for (const auto* map : {&dial_hz, &dial_profile_scale, &clock_ppm}) {
            for (const auto& [id, value] : *map) {
                (void)value;
                if (id != receiver_id && (best.empty() || id < best)) best = id;
            }
        }
        return best;
    }
};

}  // namespace ultra::ota_channel_core
