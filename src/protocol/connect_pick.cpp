#include "protocol/connect_pick.hpp"

#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"

namespace ultra {
namespace protocol {
namespace connect_pick {

namespace {

bool commonSupportsWaveform(uint8_t local_caps, uint8_t remote_caps, WaveformMode mode) {
    const uint8_t bit = connection_policy::modeToCapabilityBit(mode);
    return bit != 0 && (local_caps & bit) != 0 && (remote_caps & bit) != 0;
}

}  // namespace

LadderPick ladderPick(const Measurement& m, const Forces& f, bool forced_waveform,
                      uint8_t local_caps, uint8_t remote_caps) {
    const bool forced_profile = f.connect_mod != Modulation::AUTO || f.connect_rate != CodeRate::AUTO ||
                                f.connect_cw != 0 || f.env_rung;
    // Peak-limited transmitter: OFDM is judged at the SNR it will actually get, the MC-DPSK
    // rungs at the measured one (connection_policy::selectLadderRungPaprCorrected).
    LadderPick lp;
    lp.ofdm_selection_snr_db = m.selection_snr_db - m.papr_offset_db;
    lp.rung = m.valid ? connection_policy::selectLadderRungPaprCorrected(m.selection_snr_db, m.rate_fading,
                                                                         m.papr_offset_db)
                      : connection_policy::ladderRungForId(LadderRungId::ROBUST);
    if (m.valid && m.papr_offset_db != 0.0f) {
        const auto uncorrected = connection_policy::selectLadderRung(m.selection_snr_db, m.rate_fading);
        LOG_MODEM(INFO,
                  "Connection: PAPR correction %.1f dB (peak-limited TX): OFDM judged at "
                  "%.1f dB, measured %.1f dB -> %s%s",
                  m.papr_offset_db, lp.ofdm_selection_snr_db, m.selection_snr_db, lp.rung.name,
                  uncorrected.id != lp.rung.id
                      ? (isOFDMMode(uncorrected.waveform) ? " (uncorrected pick would be OFDM)"
                                                          : " (uncorrected pick would be MC-DPSK)")
                      : "");
    }
    lp.ladder_selected = m.valid && !forced_profile && !forced_waveform &&
                         commonSupportsWaveform(local_caps, remote_caps, lp.rung.waveform);
    return lp;
}

Entry entryRung(const Measurement& m, const Forces& f, const LadderPick& lp, WaveformMode negotiated,
                int mc_carriers, int mc_sps) {
    Entry e;
    e.waveform = negotiated;
    // If waveform is AUTO, select based on SNR/fading first
    if (e.waveform == WaveformMode::AUTO) {
        const auto rec = recommendWaveformAndRate(m.selection_snr_db, m.rate_fading);
        e.waveform = rec.waveform;
        LOG_MODEM(INFO, "Connection: Auto-selected waveform %s based on SNR=%.1f (%s), fading=%.2f",
                  waveformModeToString(e.waveform), m.snr_db, snrSourceToString(m.source), m.entry_fading);
    }

    // The recommendation for the negotiated waveform (MC-DPSK R1/4, the OFDM ladder's rate, ...).
    const float rec_snr = isOFDMMode(e.waveform) ? lp.ofdm_selection_snr_db : m.selection_snr_db;
    Modulation mod = Modulation::AUTO;
    CodeRate rate = CodeRate::AUTO;
    recommendDataMode(rec_snr, e.waveform, mod, rate, m.rate_fading);
    // SNR_sel: the #58 basis-CORRECTED selection value (not the raw measurement).
    LOG_MODEM(INFO, "recommendDataModeForWaveform: SNR_sel=%.1f (%s), fading=%.2f, waveform=%s -> %s %s",
              rec_snr, snrSourceToString(m.source), m.rate_fading, waveformModeToString(e.waveform),
              modulationToString(mod), codeRateToString(rate));

    if (lp.ladder_selected) {
        e.rung_id = lp.rung.id;
        if (lp.rung.waveform == WaveformMode::MC_DPSK) {
            mod = lp.rung.modulation;
            rate = lp.rung.code_rate;
        }
    }

    // The entry caps apply to wideband OFDM only (Connection::entryRateCapsApply).
    const bool entry_caps = e.waveform == WaveformMode::OFDM_CHIRP;
    // Bootstrap safety: the connect-time reading (the data-aided fade-averaged estimate, #58) can
    // overestimate first OFDM frame quality. Start one step more robust when channel is borderline.
    if (isOFDMMode(e.waveform) && entry_caps) {
        const CodeRate capped = capInitialOFDMRate(lp.ofdm_selection_snr_db, m.rate_fading, rate, mod);
        if (capped != rate) {
            LOG_MODEM(INFO, "Connection: Bootstrap cap %s -> %s for initial OFDM setup (SNR=%.1f (%s), fading=%.2f)",
                      codeRateToString(rate), codeRateToString(capped), m.snr_db,
                      snrSourceToString(m.source), m.entry_fading);
            rate = capped;
        }
    }

    // ULTRA_MAX_OFDM_RATE responder-side bootstrap cap (experiment knob).
    if (f.operator_max_rate != CodeRate::AUTO && rate > f.operator_max_rate) {
        LOG_MODEM(INFO, "Connection: ULTRA_MAX_OFDM_RATE responder cap %s -> %s",
                  codeRateToString(rate), codeRateToString(f.operator_max_rate));
        rate = f.operator_max_rate;
    }

    // Exact environment forces have the same final precedence as the serialized CONNECT fields
    // below. ULTRA_MAX_OFDM_RATE and the entry safety policies are automatic caps; they cannot
    // rewrite an explicit measurement rung.
    if (f.env_mod != Modulation::AUTO) mod = f.env_mod;
    if (f.env_rate != CodeRate::AUTO) rate = f.env_rate;

    // The automatic connect verdict is the latent controller's prior; the conservative first-group
    // rung below is only what goes on air.
    const uint8_t automatic_latent_seed_rung =
        isOFDMMode(e.waveform) ? coherentRungIndexFor(mod, rate) : kRungIdxNone;

    // The first group goes at QPSK R1/2: the connect sample is MC-DPSK-domain evidence, not a
    // coherent-OFDM payload measurement (five MPG@20 transfers entering at R3/4 completed 11/25
    // first-group frames; QPSK R1/2 then ran 24/24 groups clean).
    const auto authority_entry = capRxAuthorityInitialRung(mod, rate, entry_caps, f.env_rung);
    if (authority_entry.mod != mod || authority_entry.rate != rate) {
        LOG_MODEM(INFO,
                  "Connection: RX-AUTHORITY measured-entry probe %s %s -> QPSK R1/2 "
                  "(first coherent group owns the next decision)",
                  modulationToString(mod), codeRateToString(rate));
        mod = authority_entry.mod;
        rate = authority_entry.rate;
    }

    // The CONNECT's force wins last.
    if (f.connect_mod != Modulation::AUTO) {
        mod = f.connect_mod;
        LOG_MODEM(INFO, "Connection: Using FORCED modulation %s from initiator", modulationToString(mod));
    }
    if (f.connect_rate != CodeRate::AUTO) {
        rate = f.connect_rate;
        LOG_MODEM(INFO, "Connection: Using FORCED code rate %s from initiator", codeRateToString(rate));
    }

    // What the negotiated waveform carries (a differential force runs as QPSK on OFDM): the
    // CONNECT_ACK commits that, not the request (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT).
    if (const Modulation carried = connection_policy::committedModulationFor(e.waveform, mod); carried != mod) {
        LOG_MODEM(WARN, "Connection: %s is not carried on %s; committing %s", modulationToString(mod),
                  waveformModeToString(e.waveform), modulationToString(carried));
        mod = carried;
    }

    e.forced_rung = f.env_rung || f.connect_mod != Modulation::AUTO || f.connect_rate != CodeRate::AUTO;
    e.latent_seed = isOFDMMode(e.waveform)
                        ? (e.forced_rung ? coherentRungIndexFor(mod, rate) : automatic_latent_seed_rung)
                        : kRungIdxNone;
    e.mod = mod;
    e.rate = rate;

    // Codewords per frame: the CONNECT's when it names some, else the MC-DPSK rung's, else the
    // channel's recommendation; then ULTRA_FRAME_CW.
    e.cw = (f.connect_cw != 0)
               ? v2::sanitizeFixedFrameCodewords(f.connect_cw)
               : (lp.ladder_selected && lp.rung.waveform == WaveformMode::MC_DPSK
                      ? lp.rung.cw_count
                      : connection_policy::recommendCWCountForChannel(mod, rate, e.waveform, m.entry_fading,
                                                                      m.snr_db));
    if (e.rung_id == LadderRungId::UNKNOWN) {
        if (e.waveform == WaveformMode::MC_DPSK) {
            e.rung_id = connection_policy::rungForMCDPSKConfig(mod, mc_carriers, mc_sps, e.cw).id;
        } else if (e.waveform == WaveformMode::OFDM_CHIRP) {
            e.rung_id = LadderRungId::OFDM_CHIRP;
        } else if (e.waveform == WaveformMode::OFDM_NARROW) {
            e.rung_id = LadderRungId::OFDM_NARROW;
        }
    }
    if (f.env_frame_cw != 0) {
        LOG_MODEM(INFO, "Connection: ULTRA_FRAME_CW responder override %d -> %d", e.cw, f.env_frame_cw);
        e.cw = f.env_frame_cw;
    }
    return e;
}

}  // namespace connect_pick
}  // namespace protocol
}  // namespace ultra
