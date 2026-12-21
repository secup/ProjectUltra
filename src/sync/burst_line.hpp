#pragma once

// Where a burst's frames lie while the call's clock is unmeasured (docs/design/sync.md, Drift
// inside a burst): the frames' own first arrivals, each heard before its frame is read, on one
// line: the lowest capped cost a bounded search finds, all of them weighed again at every frame: an
// arrival off the line the others make, a path switch, costs a constant and cannot pull it, nor can
// an early one keep the later ones out.

#include <span>
#include <vector>

namespace ultra::sync {

class BurstLine {
   public:
    // What one arrival strays by around the drift: the paths the pair cannot separate and its
    // noise, a quarter of the window's advance.
    static constexpr double kArrivalSigma = 6.0;
    // The clocks' difference before any arrival: 20-50 ppm is common, cheap cards reach 100-200.
    static constexpr double kSlopeSigma = 100e-6;
    // The sigmas past which an arrival is not the burst's, its cost capped there.
    static constexpr double kCapSigmas = 3.0;

    // `place_sigma`: how far the burst's own place may be off, samples.
    explicit BurstLine(double place_sigma) : place_sigma_(place_sigma) {}

    // A frame `nominal` sender samples after the burst's first, first heard `offset` samples after
    // its nominal place there.
    void add(double nominal, double offset);
    // The line at `nominal`: how far from its nominal place a frame there lies.
    double at(double nominal) const { return line_.at(nominal); }
    double slope() const { return line_.slope; }

   private:
    struct Arrival {
        double nominal;
        double offset;
        friend bool operator==(const Arrival&, const Arrival&) = default;
    };
    struct Line {
        double offset = 0.0;
        double slope = 0.0;
        double at(double nominal) const { return offset + slope * nominal; }
    };
    bool fits(const Line& line, const Arrival& arrival) const;
    double cost(const Line& line) const;
    // The most probable line through `arrivals` alone, with the priors.
    Line through(std::span<const Arrival> arrivals) const;
    // `line` refitted on the arrivals it fits until they stay the same.
    Line refined(Line line) const;

    double place_sigma_;
    std::vector<Arrival> arrivals_;
    Line line_;
};

}  // namespace ultra::sync
