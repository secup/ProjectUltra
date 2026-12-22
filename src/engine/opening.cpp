#include "engine/opening.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>

#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::engine {

std::size_t openingSlots(Band band, RungCode first, double peer_snr_db, link::PeerTiming timing) {
    const std::size_t window = dataWindow(band, first);
    if (!isOfdm(first)) return window;
    const auto full = [&](RungCode rung) {
        return bandCarries(band, rung)
                   ? fullRate(band, rung, timing.my_deaf_after, timing.peer_deaf_after)
                   : 0.0;
    };
    const std::optional<RungCode> next = rate::connectPick(peer_snr_db, rate::ladderOf(full));
    if (!next) return window;
    const SampleTime member = dataBurstSamples(band, first, 2) - dataBurstSamples(band, first, 1);
    const bool pays = frameBytes(band, first) / secondsFromSamples(member) < full(*next);
    return pays ? std::min(link::kOpeningSlots, window) : window;
}

}  // namespace ultra::engine
