#include "engine/opening.hpp"

#include <optional>

#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::engine {

std::size_t openingSlots(Band band, RungCode first, double peer_snr_db, link::PeerTiming timing) {
    const auto full = [&](RungCode rung) {
        return fullRate(band, rung, timing.my_deaf_after, timing.peer_deaf_after);
    };
    const std::optional<RungCode> next = rate::connectPick(peer_snr_db, rate::ladderOf(full));
    if (!next) return dataWindow(band, first);
    const SampleTime member = dataBurstSamples(band, first, 2) - dataBurstSamples(band, first, 1);
    return frameBytes(band, first) / secondsFromSamples(member) < full(*next)
               ? link::kOpeningSlots
               : dataWindow(band, first);
}

}  // namespace ultra::engine
