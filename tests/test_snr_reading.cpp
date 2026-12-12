// A reading carries the waveform it was taken on (its level and rung) and the frame's channel SNR
// (INV-SNR-SCALE-001). The reading-to-channel offset map this test pinned (INV-SNR-READING-001,
// channelSnrDb) was deleted 2026-12-11: the channel SNR is measured per span (phy/core/snr_scale.hpp).

#include "ultra/snr_reading.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ota_channel_core/models.hpp"
#include "phy/core/snr_scale.hpp"

#include <cmath>
#include <cstdio>

using namespace ultra;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

}  // namespace

int main() {
    check(mcDpskReadingLevel(Modulation::DBPSK, true) == ReadingLevel::McDpskData &&
              mcDpskReadingLevel(Modulation::DQPSK, true) == ReadingLevel::McDpskData &&
              mcDpskReadingLevel(Modulation::DBPSK, false) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::MFSK16, true) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::MFSK16_FAST, true) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::AUTO, false) == ReadingLevel::McDpskControl,
          "DATA frames on DBPSK/DQPSK ride the data clip; control frames and 16-FSK the control scale");

    SnrReading r;
    check(!r.valid() && !r.channel.estimated(), "a default reading is invalid and carries no channel SNR");
    r.db = 3.0f;
    r.source = SNRSource::MCDPSK_IN_BAND;
    r.level = ReadingLevel::McDpskControl;
    check(r.valid() && !r.channel.estimated(),
          "a reading is valid on its own; its channel SNR is the decoder's (snr_scale), never derived from it");

    // The channel scale's one constant is its formula over the constants it names: the hardware TX
    // peak and the simulator's noise reference RMS.
    const double peak = ultra::radio::kHardwareTxDefaultPeakTarget;
    const double ref = ultra::ota_channel_core::kModemReferenceInBandRms;
    const double pep_over_channel = 10.0 * std::log10((peak * peak / 2.0) / (ref * ref));
    std::printf("kPepOverChannelDb %.5f, formula %.5f\n", snr_scale::kPepOverChannelDb, pep_over_channel);
    check(std::fabs(snr_scale::kPepOverChannelDb - pep_over_channel) < 1e-4,
          "kPepOverChannelDb is 10 log10((peak^2 / 2) / reference RMS^2)");

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
