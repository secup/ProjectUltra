#pragma once

// How long after a chirp's start a detector may take to report it, by where the chirp starts
// (docs/design/sync.md): the most it needs to know every rival, or a tighter bound where a frame
// that must be answered sooner may come.

#include <algorithm>
#include <cassert>
#include <iterator>
#include <limits>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::sync {

class ReportSchedule {
   public:
    // Every chirp within `bounded` until setBounded says otherwise; `full` knows every rival.
    ReportSchedule(SampleTime bounded, SampleTime full) : bounded_(bounded), full_(full) {
        assert(0 < bounded && bounded <= full);
    }

    // Chirps starting at `from` or after are held to the bound, or not. `heard`: the samples the
    // detector has taken. A start already decided keeps the lag it had, and so does one whose new
    // deadline has passed: undecidedFrom never decreases, nor passes a pair still waiting.
    void setBounded(bool bounded, SampleTime from, SampleTime heard) {
        const SampleTime start =
            std::max({from, undecidedFrom(heard), heard - (bounded ? bounded_ : full_)});
        std::erase_if(spans_, [start](const Span& span) { return span.from >= start; });
        if (spans_.empty() || spans_.back().bounded != bounded) spans_.push_back({start, bounded});
        while (spans_.size() > 1 && spans_[1].from <= undecidedFrom(heard))
            spans_.erase(spans_.begin());
    }

    SampleTime lagAt(SampleTime start) const {
        auto in_force = spans_.begin();
        for (auto it = spans_.begin(); it != spans_.end() && it->from <= start; ++it)
            in_force = it;
        return lagOf(*in_force);
    }

    // The earliest start a chirp may still be reported at once `heard` samples are in.
    SampleTime undecidedFrom(SampleTime heard) const {
        SampleTime from = std::numeric_limits<SampleTime>::min();
        for (auto it = spans_.begin(); it != spans_.end(); ++it) {
            from = std::max(it->from, heard - lagOf(*it));
            const auto next = std::next(it);
            if (next == spans_.end() || from < next->from) break;
        }
        return from;
    }

    SampleTime bounded() const { return bounded_; }
    SampleTime full() const { return full_; }

   private:
    struct Span {
        SampleTime from;
        bool bounded;
    };
    SampleTime lagOf(const Span& span) const { return span.bounded ? bounded_ : full_; }

    SampleTime bounded_;
    SampleTime full_;
    std::vector<Span> spans_{{std::numeric_limits<SampleTime>::min(), true}};  // ascending from
};

}  // namespace ultra::sync
