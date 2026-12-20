#pragma once

// The frames of OFDM bursts, each rendered alone and kept for the bursts that reuse it
// (docs/design/engine.md, Turn timing): a member's audio is a function of its geometry, rung, air
// bytes and the peak, a head's of its descriptor (or first member), order, geometry and the peak.
// A resend, or the next burst of an epoch, reuses them; only the joins are new, and they go on the
// assembled copy, never into the cache.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::tx {

class OfdmRenderCache {
   public:
    explicit OfdmRenderCache(double peak);

    // ofdmBurst(tables, rung, airs, order, peak), sample for sample, from the frames kept here:
    // beginBurst, then head and every member in order, assembled.
    OfdmBurst burst(const phy::OfdmTables& tables, RungCode rung, const OfdmBurstAirs& airs,
                    sync::ChirpOrder order);

    // A burst taken a frame at a time (a streamed burst joins them itself, tx::BurstStream):
    // beginBurst drops every frame no burst has used in the last kKeptBursts bursts and counts a
    // new one; head and member then give its frames in order, each rendered alone and kept if it
    // is not kept yet.
    void beginBurst();
    OfdmFrameOnAir head(const phy::OfdmTables& tables, RungCode rung, const OfdmBurstAirs& airs,
                        sync::ChirpOrder order);
    OfdmFrameOnAir member(const phy::OfdmTables& tables, RungCode rung,
                          std::span<const std::uint8_t> air);

    // Renders and keeps a member before its burst is assembled (a frame planned ahead).
    void prepare(const phy::OfdmTables& tables, RungCode rung, std::span<const std::uint8_t> air);
    // Renders and keeps a burst's head ahead: the anchor in `order` with `descriptor` (not
    // empty) on the geometry of `tables`, or the descriptor alone when not `anchored`.
    void prepareHead(const phy::OfdmTables& tables, std::span<const std::uint8_t> descriptor,
                     sync::ChirpOrder order, bool anchored,
                     sync::ChirpLength anchor = sync::ChirpLength::Full);

    double peak() const { return peak_; }

    std::size_t frames() const { return entries_.size(); }  // frames kept
    std::size_t renders() const { return renders_; }        // frames rendered, ever

    // A frame is kept through this many bursts that do not use it: a resend reuses the last
    // burst's members, a re-cut the one before's head.
    static constexpr std::size_t kKeptBursts = 2;

   private:
    struct Key {
        bool head;
        std::size_t fft_size;
        std::size_t carriers;
        std::uint8_t rung;  // a member's, or a head without a descriptor's; kNoRung's otherwise
        sync::ChirpOrder order;
        std::optional<sync::ChirpLength> anchor;  // a head's anchor chirp; none without one
        std::vector<std::uint8_t> air;            // the member's, or the head's first frame's
        bool operator==(const Key&) const = default;
    };
    struct Entry {
        Key key;
        OfdmFrameOnAir frame;
        std::size_t used;  // the last burst that used it
    };
    // The kept frame for `key`, `render()` first if it is not kept yet.
    template <class Render>
    const OfdmFrameOnAir& frame(const Key& key, Render render);
    static Key headKey(const phy::OfdmTables& tables, RungCode rung,
                       std::span<const std::uint8_t> first, sync::ChirpOrder order,
                       std::optional<sync::ChirpLength> anchor);
    static Key memberKey(const phy::OfdmTables& tables, RungCode rung,
                         std::span<const std::uint8_t> air);

    double peak_;
    std::vector<Entry> entries_;
    std::size_t bursts_ = 0;
    std::size_t renders_ = 0;
};

}  // namespace ultra::tx
