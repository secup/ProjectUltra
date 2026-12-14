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

struct Setup {
    Rung rung;
    phy::OfdmGeometry geometry;
    std::optional<sim::FadingProfile> fading;
    tx::OfdmPeakControl control;
    sync::ChirpOrder order;
    double dial_hz;
    double clock_ppm;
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
};

struct Truth {
    Lock sent;
    std::span<const std::uint8_t> block;
    double cp;
    double spacing;        // receive-clock samples
    double spacing_error;  // receive spacing less nominal spacing
};

std::uint32_t checkKey();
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
};

int selfTest();

}  // namespace ultra::synccost
