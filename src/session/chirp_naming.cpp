#include "session/chirp_naming.hpp"

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "rate/chirp_choice.hpp"
#include "rx/data_shape.hpp"
#include "rx/robust_receiver.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"

namespace ultra::session {

sync::ChirpLength chirpFor(Band band, const rx::RobustShape& next, PeerReading reading,
                           SampleTime retry) {
    if (!sync::hasShortChirp(band)) return sync::ChirpLength::Full;
    const SampleTime saved =
        static_cast<SampleTime>(sync::anchorSamples(sync::chirpOf(band, sync::ChirpLength::Full)) -
                                sync::anchorSamples(sync::chirpOf(band, sync::ChirpLength::Short)));
    return rate::shortChirpPays(next, reading.channel_snr_db, reading.prior_bound_hz,
                                secondsFromSamples(retry), secondsFromSamples(saved))
               ? sync::ChirpLength::Short
               : sync::ChirpLength::Full;
}

// Rate has measured the short chirp ahead of some shapes only; any other takes the Full anchor.
sync::ChirpLength dataChirpFor(Band band, RungCode rung, PeerReading reading, SampleTime retry) {
    const Rung* found = rungOfCode(rung);
    if (found == nullptr) return sync::ChirpLength::Full;
    const rx::RobustShape shape = isOfdm(*found)
                                      ? rx::RobustShape{found->modulation, rx::ofdmDataCode(*found)}
                                      : rx::robustDataShape(*found);
    return chirpFor(band, shape, reading, retry);
}

}  // namespace ultra::session
