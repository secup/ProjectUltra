#pragma once

// The constellation's pixels, with no window: every received point a round dot of its own on the
// display's pixels (docs/design/app.md, The constellation).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "app/gui/colour_map.hpp"
#include "app/received_constellation.hpp"

namespace ultra::app::gui {

class ConstellationImage {
   public:
    // All that `received` shows, on `side` x `side` pixels, each dot `dot_radius` of them in
    // radius. The same whatever was painted before.
    // An image follows one `received`: it tells the members by their numbers.
    void paint(const ReceivedConstellation& received, std::size_t side, float dot_radius);
    // A thin ring over it, of a hue no dot has, its lengths in pixels.
    void ring(float x, float y, float radius, float width);
    // Row by row from the top.
    std::span<const Rgba> pixels() const { return pixels_; }

   private:
    struct Dot {
        std::size_t side;
        double pixels_per_unit;
        float radius;
    };
    // The members that have come up fully all fade alike, so their dots are added up once.
    struct Settled {
        std::uint64_t first = 0;  // the members' numbers
        std::uint64_t past = 0;   // one past the last
        std::size_t side = 0;
        float radius = 0.0F;
        friend bool operator==(const Settled&, const Settled&) = default;
    };

    static void addDots(const engine::MemberPoints& member, float light, const Dot& dot,
                        std::vector<float>& onto);
    // How bright each member's dots are, by its age and by how many newer ones there are.
    void lightMembers(const ReceivedConstellation& received, const Dot& dot);
    // Those of `received` that are settled, as bright as they are now times the returned factor.
    float settle(const ReceivedConstellation& received, const Dot& dot);

    std::vector<double> member_light_;  // as received.members()
    Settled settled_;
    std::vector<float> settled_light_;
    std::vector<float> light_;
    std::size_t side_ = 0;
    std::vector<Rgba> pixels_;
};

}  // namespace ultra::app::gui
