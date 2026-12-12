#pragma once

// One OFDM frame's CFO reading, the value every decode path feeds the session's CFO tracker
// (INV-CFO-FRAME-001, 2026-12-12).
//
// A frame is demodulated at a CFO: the tracker's value, plus the LTS stage's correction when the
// prior is uncertified (lts_cfo_update.hpp). Its pilots' common-phase slope over the data symbols
// (cpe_cfo.hpp) then measures what is left: +-0.05 Hz over 28 symbols where the LTS pair reads
// +-0.4 Hz at 10 dB and +-1.3 Hz at 3 dB. The frame's CFO is the demodulation CFO plus that slope
// when the slope reads an error at the LTS stage's own 3-sigma test (with the regression's
// degrees of freedom); a slope inside the test leaves the demodulation CFO. The value may be
// CERTIFIED (the LTS stage then never corrects it, lts_cfo::gain -> 0) when the slope is the
// finer of the two readings (cpe_cfo::certifies) and confirms the value it certifies
// (cpe_cfo::confirms: applied, or inside the plain 3-sigma band).
//
// Until 2026-12-12 only a control frame decoded on its first-peek path read its CFO this way. A
// data frame - lone, group head, late join, burst member - fed back the demodulation CFO alone,
// clamped to 2 Hz from the tracker's value, and a lone data frame never certified: an uncertified
// prior 4 Hz off the link left the session at prior + 2 after a decoded frame (B5), and a decoded
// data frame never refined a certified value at all (its slope was read only to decide a CFO step
// on a failure). The same control frame got either rule depending on which path decoded it.

#include "ofdm/cpe_cfo.hpp"
#include "ofdm/lts_cfo_update.hpp"

#include <cmath>

namespace ultra {
namespace frame_cfo {

struct Reading {
    double cfo_hz = 0.0;         // the frame's CFO: demodulation CFO + the slope when applied
    bool slope_applied = false;  // the slope read an error (3 sigma, t with K - 2 dof)
    bool certifies = false;      // the value may be certified (finer than the LTS pair, confirmed)
};

inline Reading read(const cpe_cfo::FrameMeasurement& m, double demod_cfo_hz) {
    Reading r;
    r.slope_applied =
        cpe_cfo::significant(m.cpe, lts_cfo::significanceThreshold(m.cpe.symbols - 1));
    r.cfo_hz = demod_cfo_hz + (r.slope_applied ? m.cpe.cfo_hz : 0.0);
    r.certifies = cpe_cfo::certifies(m) &&
                  cpe_cfo::confirms(m.cpe, r.slope_applied, lts_cfo::kSignificanceSigmas);
    return r;
}

}  // namespace frame_cfo
}  // namespace ultra
