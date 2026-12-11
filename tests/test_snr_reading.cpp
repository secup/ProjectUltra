// INV-SNR-READING-001: a reading carries the waveform it was taken on, and ONE function maps it onto
// the channel scale. Each offset is pinned to its source: the measured CONNECT offset, the peak
// control model's data-over-control gap, and the rung catalog's OFDM crest gap.

#include "protocol/rung_catalog.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/snr_reading.hpp"
#include "ultra/tx_level.hpp"

#include <cmath>
#include <cstdio>

using namespace ultra;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}
bool near(float a, float b, float tol = 1e-4f) { return std::abs(a - b) <= tol; }

}  // namespace

int main() {
    const float control = tx_level::readingBelowChannelDb(ReadingLevel::McDpskControl,
                                                          Modulation::DBPSK, CodeRate::AUTO);
    check(near(control, 5.4f), "a CONNECT reads 5.4 dB under the channel (the measured offset)");

    const float gap = peak_control::mcDpskDbpskDataOverControlReadingDb();
    const float data = tx_level::readingBelowChannelDb(ReadingLevel::McDpskData, Modulation::DBPSK,
                                                       CodeRate::AUTO);
    std::printf("data over control %.2f dB -> a DATA frame reads %.2f under the channel\n", gap, data);
    check(near(data, 5.4f - gap) && (!peak_control::enabled() || near(gap, 2.94f, 0.01f)),
          "a DBPSK/DQPSK DATA frame reads the data clip's gain over the control clip higher (2.94 dB)");

    for (uint8_t id = 1; id <= protocol::rung::kOfdmCount; ++id) {
        const auto* r = protocol::rung::ofdm(id);
        const float o = tx_level::readingBelowChannelDb(ReadingLevel::Ofdm, r->mod, r->rate);
        if (!near(o, 5.4f + tx_level::ofdmBelowHandshakeDb(r->mod, r->rate))) {
            check(false, "an OFDM rung reads its crest gap from the CONNECT");
        }
    }
    const float qpsk12 = tx_level::readingBelowChannelDb(ReadingLevel::Ofdm, Modulation::QPSK,
                                                         CodeRate::R1_2);
    std::printf("OFDM QPSK R1/2 reads %.2f dB under the channel\n", qpsk12);
    check(!peak_control::enabled() || near(qpsk12, 5.4f - 2.83f, 0.01f),
          "OFDM QPSK R1/2 reads 2.57 dB under the channel (its catalog crest gap -2.83 from the CONNECT)");
    check(std::isnan(tx_level::readingBelowChannelDb(ReadingLevel::Ofdm, Modulation::DBPSK,
                                                     CodeRate::R1_2)),
          "an off-catalog OFDM rung has no offset");
    check(std::isnan(tx_level::readingBelowChannelDb(ReadingLevel::Unknown, Modulation::AUTO,
                                                     CodeRate::AUTO)),
          "an unknown level has no offset");

    check(mcDpskReadingLevel(Modulation::DBPSK, true) == ReadingLevel::McDpskData &&
              mcDpskReadingLevel(Modulation::DQPSK, true) == ReadingLevel::McDpskData &&
              mcDpskReadingLevel(Modulation::DBPSK, false) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::MFSK16, true) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::MFSK16_FAST, true) == ReadingLevel::McDpskControl &&
              mcDpskReadingLevel(Modulation::AUTO, false) == ReadingLevel::McDpskControl,
          "DATA frames on DBPSK/DQPSK ride the data clip; control frames and 16-FSK the control scale");

    SnrReading r;
    check(!r.valid() && std::isnan(channelSnrDb(r)), "a default reading is invalid and maps nowhere");
    r.db = 3.0f;
    r.source = SNRSource::MCDPSK_IN_BAND;
    r.level = ReadingLevel::McDpskControl;
    check(r.valid() && near(channelSnrDb(r), 8.4f), "a 3 dB CONNECT reading is an 8.4 dB channel");

    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
