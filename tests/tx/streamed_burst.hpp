#pragma once

// A burst's frames fed to BurstStream one at a time, drained after each as the engine's pump
// drains it: what went out, and whether the stream stopped (tx.md, The stream).

#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "tx/burst_stream.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

struct Streamed {
    std::vector<float> samples;
    bool stopped = false;
};

inline Streamed streamed(std::span<const OfdmFrameOnAir> frames, double peak,
                         const phy::OfdmGeometry& g, std::span<const float> taps) {
    BurstStream s(peak, g, taps);
    Streamed out;
    auto drain = [&] {
        for (BurstStream::Next n = s.next();
             n.step != BurstStream::Step::Wait && n.step != BurstStream::Step::End; n = s.next()) {
            out.samples.insert(out.samples.end(), n.samples.begin(), n.samples.end());
            if (n.step == BurstStream::Step::Stop) {
                out.stopped = true;
                return;
            }
        }
    };
    for (const OfdmFrameOnAir& frame : frames) {
        s.add(frame);
        drain();
        if (out.stopped) return out;
    }
    s.finish();
    drain();
    return out;
}

}  // namespace ultra::tx
