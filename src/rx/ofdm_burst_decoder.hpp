#pragma once

// The decoder an OFDM burst expectation prepares once, shared by every reader of it: the front
// end, the burst's places with and without its anchor, the descriptor's and each rung's tables and
// codes, and the reply window's search. rx-internal: the readers' .cpp files include it.

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "fec/codec.hpp"
#include "phy/ofdm_rx.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "sync/burst_places.hpp"
#include "sync/lts_search.hpp"
#include "wire/control_frame.hpp"
#include "wire/known_block.hpp"

namespace ultra::rx {

// One rung's demodulation tables and code (the descriptor's has no rung).
struct Format {
    RungCode rung;
    phy::OfdmTables tables;
    fec::Codec codec;

    Format(RungCode code, const phy::OfdmShape& shape, fec::CodeSpec spec)
        : rung(code), tables(phy::ofdmTables(shape)), codec(spec) {}
};

struct OfdmBurstDecoder {
    phy::OfdmFrontEnd front;
    sync::OfdmBurstPlaces places;
    sync::OfdmBurstPlaces chirpless;  // the same burst without its anchor
    OfdmBurstExpectation expected;
    std::optional<ReadBudget> budget;  // the station's (rx.md, Read budget); none: every read runs
    Format descriptor;
    wire::KnownBits head;
    std::vector<Format> data;
    std::shared_ptr<PriorPool> pool;
    std::optional<sync::LtsSearch> search;  // over the reply window, when there is one

    OfdmBurstDecoder(const phy::OfdmShape& settled, const OfdmBurstExpectation& burst,
                     std::optional<ReadBudget> read_budget, std::shared_ptr<PriorPool> path_pool);

    // The descriptor's format for no rung, else that rung's (one the expectation prepared).
    Format& format(std::optional<RungCode> rung);

    // A descriptor says whether a chirp heads its burst: the anchored reader takes only one that
    // says so, the structure reader only one that says not (rx.md, OFDM bursts without the anchor).
    std::optional<wire::Descriptor> parse(std::span<const std::uint8_t> info, bool anchored) const;
};

}  // namespace ultra::rx
