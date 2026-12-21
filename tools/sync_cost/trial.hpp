#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "rx/ofdm_frame_reader.hpp"
#include "sim/path.hpp"
#include "sync/chirp_detector.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::synccost {

// How the acquired arm finds the frame: its dual chirp, or (S7) its LTS pair after a reply
// window of noise, at the CFO prior the call's tracker would hold (sync::LtsSearch). ShortChirp:
// its short dual chirp (sync::ChirpLength::Short), the frame read at that prior, as rx reads one.
enum class Acquire : std::uint8_t { Chirp, Structure, ShortChirp };

struct Setup {
    Rung rung;
    phy::OfdmGeometry geometry;
    std::optional<sim::FadingProfile> fading;
    tx::OfdmPeakControl control;
    sync::ChirpOrder order;
    double dial_hz;
    double clock_ppm;
    Acquire acquire = Acquire::Chirp;
    double prior_error_hz =
        0.0;  // structure and short chirp: the prior's error against the true dial
    // --tx-clip station: the rung as the station sends it (tx::ofdmAirSettings at unit peak:
    // `control` its held clip, and its final limit), in place of `control` with no limit.
    bool station = false;
    // --place lts: a chirp's frame starts at its LTS pair's first arrival (sync::LtsPlacement).
    bool lts_place = false;
};

// One outcome per transmission, including a CRC pass on incorrect bits.
enum class Result : std::uint8_t { Success, Miss, WrongLock, DecodeFailure, WrongAccept };

struct Arm {
    Result result = Result::Miss;
    bool wrong_order = false;
    std::size_t attempts = 0;
    bool alternate = false;
    double seconds = 0.0;  // CPU in this arm, excluding rendering and truth scoring
};

struct Events {
    std::size_t companions = 0, other = 0;
    std::size_t wrong_order_in_cp = 0;  // all such detections, including the winner
    // Descriptive tags can overlap within the companions.
    std::size_t reversed = 0, early = 0, late = 0, offset = 0;

    std::size_t total() const { return companions + other; }
    void add(const Events& events);
    friend bool operator==(const Events&, const Events&) = default;
};

struct Trial {
    Arm acquired;
    Arm handed;
    Events events;
    double es_n0_db;
};

struct Lock {
    rx::OfdmOrigin origin;
    sync::ChirpOrder order;
    double heard_cfo_hz = 0.0;  // the detection's own reading, whatever prior the frame is read at
};

struct Truth {
    Lock sent;
    std::span<const std::uint8_t> block;
    double cp;
    double spacing;        // receive-clock samples
    double spacing_error;  // receive spacing less nominal spacing
};

std::uint32_t checkKey();
// The dual chirp the setup's frame goes behind (structure: the full one, for its bands).
const sync::ChirpGeometry& anchorOf(const Setup& setup);
rx::OfdmOrigin originOf(const phy::OfdmGeometry& g, double start, double ratio, double cfo_hz);
Arm score(const Truth& truth, std::span<const Lock> locks, const rx::OfdmDecision& decision);
Events extras(const Truth& truth, std::span<const Lock> locks);

// The strongest detection is first, chosen without the truth. The paired reader sees
// precisely the same analytic samples on both calls.
class Runner {
   public:
    explicit Runner(const Setup& setup);
    Trial run(std::uint64_t seed, double snr_db);

   private:
    Setup setup_;
    phy::OfdmTables tables_;
    fec::Codec codec_;
    std::vector<float> taps_;
    phy::OfdmFrontEnd front_;
    Arm read(std::span<const dsp::Complex> stream, const Truth& truth, std::span<const Lock> locks);
    Arm readInOrder(std::span<const dsp::Complex> stream, const Truth& truth,
                    std::span<const Lock> locks);
};

int selfTest();

}  // namespace ultra::synccost
