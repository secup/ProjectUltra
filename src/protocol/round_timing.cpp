#include "round_timing.hpp"

#include <algorithm>

namespace ultra::protocol::round_timing {

namespace {

uint32_t ceilMs(uint64_t samples) {
    const uint64_t ms = (samples * 1000u + airtime::kSampleRateHz - 1u) / airtime::kSampleRateHz;
    return static_cast<uint32_t>(std::min<uint64_t>(ms, 0xFFFFFFFFull));
}

uint32_t saturatingSum(uint64_t total) {
    return static_cast<uint32_t>(std::min<uint64_t>(total, 0xFFFFFFFFull));
}

}  // namespace

uint32_t receiverResponseMs(uint64_t remaining_data_samples) {
    return saturatingSum(static_cast<uint64_t>(ceilMs(remaining_data_samples)) / 2u +
                         kReceiverResponseFixedMs);
}

uint32_t decodeLagMs(uint64_t longest_frame_samples) {
    return std::max<uint32_t>(kDecodeLagFloorMs, ceilMs(longest_frame_samples) / 2u) +
           kAudioChainRoundTripMs;
}

uint32_t toneAckMs(uint32_t ack_symbol_ms) {
    return ceilMs(airtime::toneAckSamples(ack_symbol_ms));
}

DataRound dataRoundForSamples(uint64_t waveform_samples, uint64_t remaining_data_samples,
                              uint64_t longest_frame_samples, const airtime::Keying& keying,
                              uint32_t ack_symbol_ms) {
    DataRound r;
    r.burst_samples = waveform_samples;
    r.burst_ms = ceilMs(airtime::keyedSamples(keying, waveform_samples));
    r.rx_response_ms = receiverResponseMs(remaining_data_samples);
    r.decode_ms = decodeLagMs(longest_frame_samples);
    r.ack_ms = toneAckMs(ack_symbol_ms);
    r.guard_ms = kRoundTripGuardMs;
    r.rto_ms = saturatingSum(static_cast<uint64_t>(r.burst_ms) + r.rx_response_ms + r.decode_ms +
                             r.ack_ms + r.guard_ms);
    return r;
}

DataRound dataRound(const airtime::BurstShape& burst, const airtime::Keying& keying,
                    uint32_t ack_symbol_ms) {
    const uint64_t frame = airtime::frameSamples(burst.frame);
    const uint64_t remaining = burst.frames > 1 ? (burst.frames - 1) * frame : 0;
    return dataRoundForSamples(airtime::burstSamples(burst), remaining, frame, keying,
                               ack_symbol_ms);
}

}  // namespace ultra::protocol::round_timing
