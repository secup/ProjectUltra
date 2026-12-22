// Which call frames a sender could key: the checks a parser and a transmitter share
// (control_frame.hpp).

#include <cmath>
#include <variant>

#include "base/rung.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

namespace {

bool betweenTwoStations(const ControlFrame& frame) {
    const auto unicast = [](StationHash id) {
        return id != kNoStation && id.value < kEveryStation.value;
    };
    return unicast(frame.from) && unicast(frame.to) && frame.from != frame.to;
}

}  // namespace

bool validCallBurst(const ControlFrame& frame) {
    const auto* f = std::get_if<CallBurst>(&frame.body);
    return f && betweenTwoStations(frame) && isOfdm(f->rung) && f->frames >= 1 &&
           f->frames <= kMaxDescriptorFrames && f->deaf_after_ms <= kMaxDeafMs;
}

bool validShortCall(const ControlFrame& frame) {
    if (!betweenTwoStations(frame)) return false;
    if (const auto* f = std::get_if<ShortConnect>(&frame.body)) {
        return validWaveformMask(f->waveform_mask) && f->forced_rung.value <= kMaxRungCode &&
               f->deaf_after_ms <= kMaxDeafMs &&
               (f->answer_code == ControlCode::Bits224 || f->answer_code == ControlCode::Bits336);
    }
    const auto* f = std::get_if<ShortConnectAck>(&frame.body);
    return f && rungOfCode(f->rung) != nullptr && !std::isnan(f->selection_snr_db) &&
           f->channel <= ChannelVerdict::FastFading && f->deaf_after_ms <= kMaxDeafMs;
}

}  // namespace ultra::wire
