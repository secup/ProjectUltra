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
#include "sync/lts_placement.hpp"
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

// The formats a receiver has built, kept across its expectations: building a rung's code is most
// of an expectation's cost (the data rungs' about 100 ms on the Mac, Codex measured 170-215 ms on
// Windows), and a call's expectations ask for the same few. A receiver's decoders share it on the
// receiver's thread, one decode at a time; it holds at most every rung's format per geometry.
class FormatCache {
   public:
    std::shared_ptr<Format> get(RungCode rung, const phy::OfdmShape& shape,
                                const fec::CodeSpec& spec);

   private:
    std::vector<std::shared_ptr<Format>> formats_;
};

struct OfdmBurstDecoder {
    phy::OfdmFrontEnd front;
    sync::OfdmBurstPlaces places;
    // The same burst after a short anchor, where the band has one (sync.md, Short chirps).
    std::optional<sync::OfdmBurstPlaces> short_places;
    sync::OfdmBurstPlaces chirpless;  // the same burst without its anchor
    OfdmBurstExpectation expected;
    std::optional<ReadBudget> budget;  // the station's (rx.md, Read budget); none: every read runs
    std::shared_ptr<Format> descriptor;
    wire::KnownBits head;  // the descriptor's known bits; none under a first contact
    std::vector<std::shared_ptr<Format>> data;
    std::shared_ptr<PriorPool> pool;
    // An anchored burst's place from its first LTS pair; none where the pair cannot tell the design
    // channel's paths apart (500 Hz).
    std::optional<sync::LtsPlacement> placement;
    std::optional<sync::LtsSearch> search;  // over the reply window, when there is one

    OfdmBurstDecoder(const phy::OfdmShape& settled, const OfdmBurstExpectation& burst,
                     std::optional<ReadBudget> read_budget, std::shared_ptr<PriorPool> path_pool,
                     FormatCache& formats);

    // The descriptor's format for no rung, else that rung's (one the expectation prepared).
    Format& format(std::optional<RungCode> rung);

    // A descriptor says whether a chirp heads its burst: the anchored reader takes only one that
    // says so, the structure reader only one that says not (rx.md, OFDM bursts without the anchor).
    // With it, what the members are accepted by.
    std::optional<FirstBurst> parse(std::span<const std::uint8_t> info, bool anchored) const;
    // The descriptor's known bits, and its other reading's behind a chirp.
    void pinHead(OfdmCandidate& candidate, bool anchored) const;
    // A new caller's pool, started once its descriptor is accepted: one refused leaves nothing.
    std::shared_ptr<PriorPool> firstPool(wire::StationHash caller) const;

   private:
    std::optional<FirstBurst> open(std::span<const std::uint8_t> info) const;
};

}  // namespace ultra::rx
