// A reading carries the waveform it was taken on (its level and rung) and the frame's channel SNR
// (INV-SNR-SCALE-001). The reading-to-channel offset map this test pinned (INV-SNR-READING-001,
// channelSnrDb) was deleted 2026-12-11: the channel SNR is measured per span (phy/core/snr_scale.hpp).

#include "ultra/snr_reading.hpp"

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

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
