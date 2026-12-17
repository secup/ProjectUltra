#include "ofdm_fer/recording.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include "sim/random.hpp"

namespace ultra::ofdmfer {

namespace {

std::size_t tailOf(const tx::OfdmFrameOnAir& frame, std::size_t nominal) {
    if (nominal == 0 || frame.frame_samples != nominal ||
        frame.frame_start > frame.samples.size() ||
        nominal > frame.samples.size() - frame.frame_start)
        throw std::invalid_argument("TX render does not contain the expected PHY frame");
    return frame.samples.size() - frame.frame_start - nominal;
}

}  // namespace

void RecordingInterval::include(const tx::OfdmFrameOnAir& frame) {
    const std::size_t tail = tailOf(frame, nominal);
    before = std::max(before, frame.frame_start);
    after = std::max(after, tail);
}

std::size_t RecordingInterval::append(const tx::OfdmFrameOnAir& frame,
                                      std::vector<float>& audio) const {
    const std::size_t tail = tailOf(frame, nominal);
    if (frame.frame_start > before || tail > after)
        throw std::invalid_argument("TX render extends outside the paired recording");
    std::size_t end = audio.size();
    for (const auto n : {before, nominal, after}) {
        if (n > audio.max_size() - end) throw std::length_error("TX recording too long");
        end += n;
    }
    const std::size_t first = audio.size() + before;
    audio.resize(end, 0.0F);
    std::ranges::copy(frame.samples,
                      std::span<float>(audio).subspan(first - frame.frame_start).begin());
    return first;
}

tx::OfdmFrameOnAir TxRender::render(const phy::OfdmTables& tables,
                                    std::span<const std::uint8_t> air) const {
    return tx::ofdmFrameOnAir(
        tables, air, {.peak = peak, .control = control, .taps = taps, .final_limit = final_limit});
}

void alignRecordings(std::span<Arm> arms, const phy::OfdmShape& shape) {
    if (std::ranges::none_of(arms, [](const Arm& arm) { return arm.tx.has_value(); })) return;
    const phy::OfdmTables tables = phy::ofdmTables(shape);
    // Support is fixed by the shape and TX settings. The probe needs only air bits and
    // consumes none of a measurement seed's random stream.
    sim::Random random(1);
    std::vector<std::uint8_t> air(shape.air_bits / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    RecordingInterval interval{.nominal = phy::frameSamples(shape)};
    for (const Arm& arm : arms)
        if (arm.tx) interval.include(arm.tx->render(tables, air));
    for (Arm& arm : arms)
        if (arm.tx) arm.tx->interval = interval;
}

}  // namespace ultra::ofdmfer
