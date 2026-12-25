#pragma once

// The constellation of one OFDM DATA member as this station's receiver read it, for a frontend to
// draw (docs/design/engine.md, The constellation).

#include <array>
#include <cstddef>
#include <limits>
#include <span>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "phy/ofdm.hpp"
#include "rx/rx_event.hpp"

namespace ultra::engine {

// One equalised data symbol, on the scale of phy's constellation tables (unit mean power).
struct ReceivedPoint {
    float i;
    float q;
    float noise;  // the complex noise power the demapper weighed it with, on that scale
};

struct MemberPoints {
    Modulation modulation = Modulation::Qpsk;
    RungCode rung = kNoRung;
    Band band = Band::Wide;
    bool decoded = false;
    SampleTime end = 0;      // one past its last sample, on the station's clock
    SampleTime samples = 0;  // its length on the air
    // The receiver's measured error vector magnitude: the points' error power over the ideal
    // points' power, in dB, each against its nearest ideal point. Where symbols are misjudged that
    // reads better than the truth. NaN: not measured.
    double evm_db = std::numeric_limits<double>::quiet_NaN();
    // The first `count` of `cells`, in air order: every data cell, but for those the receiver heard
    // nothing of.
    std::size_t count = 0;
    std::array<ReceivedPoint, phy::kOfdmMemberCells> cells{};

    std::span<const ReceivedPoint> points() const { return std::span(cells).first(count); }
};

// Takes the event's cells (they are gone from it after) into `points`; false, `points` untouched,
// for an event without any. Allocates nothing.
bool takePoints(rx::RxEvent& event, MemberPoints& points);

}  // namespace ultra::engine
