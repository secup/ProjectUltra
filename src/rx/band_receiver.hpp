#pragma once

// The robust receiver of a station that may be called on more than one band (docs/design/rx.md,
// Two bands): one RobustReceiver per band on the same audio, until a call names its band. The
// bands' chirps do not fire each other's detectors, so a frame is found by its own band's alone.

#include <cstddef>
#include <list>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "rx/robust_receiver.hpp"

namespace ultra::rx {

// A band to listen on: the frames its chirp may carry, and how soon a chirp must be reported
// (RobustReceiver's shapes and max_report_lag).
struct BandListening {
    Band band = Band::Wide;
    std::vector<RobustShape> shapes;
    std::optional<SampleTime> max_report_lag{};
};

class BandReceiver {
   public:
    // At least one band, each once. accepts: every frame's acceptance until setExpectation.
    BandReceiver(std::span<const BandListening> bands, const Acceptance& accepts);

    // From the next push on, the call's band alone: the others are given silence for its audio, so
    // their streams keep the same samples, and their events are dropped. None: every band again. A
    // band heard again gives no frame that started before: what was under way when it was left is
    // gone, so no event starts before decidedThrough. A receiver of one band always follows it.
    void follow(std::optional<Band> band);

    // As RobustReceiver's, on the band followed. With none followed: an expectation goes to every
    // band, and is of first contact (no burst, no short chirp: those are a call's); the lags are
    // the longest; decidedThrough is the earliest, and like RobustReceiver's never decreases.
    void setExpectation(const Expectation& expected, SampleTime from);
    void push(std::span<const float> audio, std::vector<RxEvent>& events);
    void finish(std::vector<RxEvent>& events);
    SampleTime decidedThrough() const;
    // Whether a chirp was found whose frame is still to have its event: never one that is gone.
    bool frameUnderWay() const;
    SampleTime longestReportLag() const;
    SampleTime decisionLag() const;
    // The last push's or finish's, of the bands listened on.
    const DecodeWork& work() const { return work_; }

    // A call's, so only with a band followed.
    void noteAck(const AckEvent& event) { followed().noteAck(event); }
    void nameShortChirp(std::optional<sync::CfoPrior> prior, SampleTime from) {
        followed().nameShortChirp(prior, from);
    }
    bool chirplessEligible(const Expectation& expected) const {
        return followed().chirplessEligible(expected);
    }
    SampleTime closureLag(const BurstExpectation& burst) const {
        return followed().closureLag(burst);
    }
    void newSession(SampleTime from, FirstBurstId first = kNoFirstBurst) {
        followed().newSession(from, first);
    }
    double clockRatio() const { return followed().clockRatio(); }
    std::size_t channelEvidenceFrames() const { return followed().channelEvidenceFrames(); }

   private:
    struct Listener {
        Band band;
        RobustReceiver receiver;
        SampleTime heard_from = 0;  // its frames that start earlier are gone (follow)
    };

    bool listens(const Listener& listener) const { return !band_ || *band_ == listener.band; }
    const RobustReceiver& followed() const;
    RobustReceiver& followed();
    SampleTime earliestDecided() const;
    // `listener`'s events from `first` on without the frames that are gone.
    static void dropGone(const Listener& listener, std::vector<RxEvent>& events, std::size_t first);

    std::list<Listener> listeners_;  // a RobustReceiver stays where it is built
    std::optional<Band> band_;       // the one followed
    SampleTime pushed_ = 0;          // the samples given
    SampleTime decided_ = 0;         // decidedThrough's floor: what it has already said
    std::vector<float> silence_;
    std::vector<RxEvent> dropped_;
    DecodeWork work_;
};

}  // namespace ultra::rx
