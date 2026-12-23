// A detector that decides at a report bound does not know every sweep that competes. The response
// of one not known yet, read by the opposite template, is recognised by its place and size and
// makes no chirp (docs/design/sync.md, Cross-response).

#include <complex>
#include <cstddef>
#include <optional>
#include <vector>

#include "check.hpp"
#include "chirp_air.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

using test::kAmplitude;
using test::kLead;
using test::kNoiseSigma;

namespace {

// Two 500 Hz sweeps of one direction, the second `apart` samples after the first, at `snr_db`.
std::vector<float> twoAlike(bool up, SampleTime apart, double snr_db) {
    const std::vector<dsp::Complex> sweep = chirpSweep(kNarrowChirp, up);
    std::vector<std::complex<double>> sent(static_cast<std::size_t>(kLead + apart) + sweep.size() +
                                           static_cast<std::size_t>(test::kNarrowCallBound));
    for (const SampleTime at : {kLead, kLead + apart})
        for (std::size_t n = 0; n < sweep.size(); ++n)
            sent[static_cast<std::size_t>(at) + n] = kAmplitude * std::complex<double>(sweep[n]);
    const sim::Random random(3);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, kAmplitude, kNoiseSigma);
    sim::Path path(path_config, random);
    std::vector<float> audio(sent.size());
    path.process(sent, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

}  // namespace

// The second sweep's cross-response lies one spacing after the first sweep, before the second is
// known at the bound: read as a sweep it made a chirp of the two at nearly every distance here.
ULTRA_TEST(aLaterSweepsResponseMakesNoChirpAtTheBound) {
    for (const double snr_db : {10.0, 40.0})
        for (const bool up : {true, false})
            for (SampleTime apart = 97'000; apart <= 103'000; apart += 2'000)
                for (const std::optional<SampleTime> bound : test::reportBounds(kNarrowChirp))
                    CHECK(test::detect(twoAlike(up, apart, snr_db), bound, kNarrowChirp).empty());
}

}  // namespace ultra::sync
