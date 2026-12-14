#include "sync_cost/trial.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <stdexcept>
#include <utility>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "dsp/resampler.hpp"
#include "sim/card.hpp"
#include "sim/noise.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync_cost/cpu.hpp"
#include "sync_cost/noise.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::synccost {

std::uint32_t checkKey() {
    // Fixed synthetic stations in one call. Its sequence is independent of the payload.
    return wire::dataKey(wire::pairKey({1}, {2}), 1);
}

namespace {

bool associated(const Truth& truth, const Lock& lock) {
    return std::abs(truth.sent.origin.first - lock.origin.first) <= truth.cp;
}

}  // namespace

Arm score(const Truth& truth, std::span<const Lock> locks, const rx::OfdmDecision& decision) {
    if (locks.empty()) return {};
    const Lock& lock = locks.front();
    const bool wrong_order = lock.order != truth.sent.order;
    Result result = Result::DecodeFailure;
    if (decision.accepted)
        result =
            std::ranges::equal(decision.info, truth.block) ? Result::Success : Result::WrongAccept;
    else if (wrong_order || !associated(truth, lock))
        result = Result::WrongLock;
    return {result, wrong_order, decision.fec_attempts,
            decision.decode == rx::OfdmDecode::Alternate};
}

void Events::add(const Events& events) {
    wrong_order_in_cp += events.wrong_order_in_cp;
    companions += events.companions;
    other += events.other;
    reversed += events.reversed;
    early += events.early;
    late += events.late;
    offset += events.offset;
}

Events extras(const Truth& truth, std::span<const Lock> locks) {
    // Attribute at most one event in the CP. Prefer the transmitted order here
    // without changing the strongest candidate already used by the reader.
    auto placed = locks.end();
    for (auto it = locks.begin(); it != locks.end(); ++it) {
        if (!associated(truth, *it)) continue;
        if (placed == locks.end()) placed = it;
        if (it->order == truth.sent.order) {
            placed = it;
            break;
        }
    }
    Events counts;
    for (auto it = locks.begin(); it != locks.end(); ++it) {
        if (associated(truth, *it) && it->order != truth.sent.order) ++counts.wrong_order_in_cp;
        if (it == placed) continue;
        // Undo the two nominal spacings used to convert a detected chirp to a
        // payload origin. Truth used two receive-clock spacings.
        const double dt = it->origin.first - truth.sent.origin.first + 2 * truth.spacing_error;
        if (std::abs(dt) > truth.spacing + truth.cp) {
            ++counts.other;
            continue;
        }
        ++counts.companions;
        if (it->order != truth.sent.order) ++counts.reversed;
        if (std::abs(dt + truth.spacing) <= truth.cp) ++counts.early;
        if (std::abs(dt - truth.spacing) <= truth.cp) ++counts.late;
        const double df = std::abs(it->origin.chirp_cfo_hz - truth.sent.origin.chirp_cfo_hz);
        // Diagnostic band around the observed 38 Hz offset. Never used for selection.
        if (df >= 33.0 && df <= 43.0) ++counts.offset;
    }
    return counts;
}

namespace {

// ofdm_fer's production length in data cells, with the information rounded down to bytes.
fec::CodeSpec codeFor(const Rung& rung) {
    constexpr std::size_t kCells = 2592;
    const auto bits = kCells * static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
    return {.info_bits = bits * rung.rate.numerator / rung.rate.denominator / 8 * 8,
            .air_bits = bits};
}

std::vector<std::uint8_t> blockFor(const fec::Codec& codec, sim::Random data) {
    std::vector<std::uint8_t> block(codec.spec().info_bits / 8);
    std::vector<std::uint8_t> content(wire::contentBytes(block.size()));
    for (auto& byte : content)
        byte = static_cast<std::uint8_t>(data.next());
    wire::sealInfoBlock(content, checkKey(), block);
    return block;
}

// The unit-RMS reference gives each pilot a squared analytic FFT amplitude 2 N^2 / K.
// Each FFT bin sees 4 N sigma^2 of noise. Project the actual filtered job onto its data.
double dataSnr(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
               const tx::OfdmKeyDown& job, double sigma) {
    std::vector<float> reference;
    phy::ofdmModulate(tables, air, 1.0, reference);
    const auto frame = std::span(job.samples).subspan(job.frame_start, job.frame_samples);
    const double coherent = tx::dataCellPowers(tables, frame, reference).coherent;
    const auto& g = tables.shape.geometry;
    const double per_bin = static_cast<double>(g.fft_size) / static_cast<double>(g.carriers);
    return dbFromPowerRatio(coherent * per_bin / (2.0 * sigma * sigma));
}

struct Recording {
    std::vector<float> real;
    std::vector<dsp::Complex> analytic;
    double frame;
    double filter_delay;
};

// The receiver and transmitter analytic filters match the frame reader fixture.
// Keep at least a symbol of lead and tail for the filters and the card resampler.
Recording render(const Setup& setup, const tx::OfdmKeyDown& job, double sigma, sim::Random random) {
    constexpr dsp::AnalyticDesign kDesign{.transition_hz = 100.0, .stopband_db = 60.0};
    dsp::AnalyticFilter tx_filter(kDesign, kSampleRateHz);
    dsp::AnalyticFilter rx_filter(kDesign, kSampleRateHz);
    const auto lead = phy::symbolSamples(setup.geometry);
    std::vector<float> played(lead, 0.0F);
    played.insert(played.end(), job.samples.begin(), job.samples.end());
    played.resize(played.size() + lead + tx_filter.delaySamples() + rx_filter.delaySamples());
    std::vector<dsp::Complex> sent(played.size());
    tx_filter.process(played, sent);
    sim::Path path({.gain = 1.0, .fading = setup.fading, .dial_offset_hz = setup.dial_hz},
                   random.child("path"));
    // Unit PEP. Put the larger of peak amplitude and noise deviation 20 dB below clipping.
    sim::Receiver receiver(
        {.noise_sigma = sigma, .rx_gain_db = -20.0 - dbFromAmplitudeRatio(std::max(1.0, sigma))},
        random.child("noise"));
    for (std::size_t n = 0; n < sent.size(); ++n)
        played[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    const double rho = 1.0 + setup.clock_ppm * 1e-6;
    Recording out;
    if (rho == 1.0)
        out.real = std::move(played);
    else
        dsp::Resampler(sim::kCardResampler, kSampleRateHz, 1.0 / rho).process(played, out.real);
    out.analytic.resize(out.real.size());
    rx_filter.process(out.real, out.analytic);
    out.filter_delay = static_cast<double>(rx_filter.delaySamples());
    out.frame = rho * static_cast<double>(lead + tx_filter.delaySamples() + job.frame_start +
                                          receiver.latencySamples()) +
                out.filter_delay;
    return out;
}

rx::OfdmOrigin originOf(const phy::OfdmGeometry& g, double start, double ratio, double cfo_hz) {
    const double free_cp = static_cast<double>(g.cp_samples) - phy::kDesignDelayS * kSampleRateHz;
    return {.first = start,
            .stride = static_cast<double>(phy::symbolSamples(g)) * ratio,
            .chirp_cfo_hz = cfo_hz,
            .phantom_bound_hz = sync::phantomBoundHz(tx::ofdmChirp(g)),
            .advance = std::floor(std::max(0.0, free_cp) / 2.0)};
}

std::vector<Lock> acquire(const Recording& recording, const phy::OfdmGeometry& g) {
    const auto& chirp = tx::ofdmChirp(g);
    sync::ChirpDetector detector(chirp, kNominalSweepsPerHour);
    std::vector<sync::ChirpDetection> found;
    detector.push(recording.real, found);
    detector.finish(found);
    if (!found.empty())
        std::iter_swap(found.begin(),
                       std::ranges::max_element(found, {}, &sync::ChirpDetection::strength));
    std::vector<Lock> locks;
    locks.reserve(found.size());
    for (const auto& detection : found) {
        // Cold clock. The remaining origin error is -(1.5 D - T/2) times fractional drift.
        const double first =
            static_cast<double>(detection.start + 2 * sync::sweepSpacingSamples(chirp)) +
            detection.start_fraction + recording.filter_delay;
        locks.push_back({originOf(g, first, 1.0, detection.cfo_hz), detection.order});
    }
    return locks;
}

phy::OfdmTables tablesFor(const Setup& setup) {
    const auto shape =
        phy::ofdmShape(setup.geometry, setup.rung.code, codeFor(setup.rung).air_bits);
    if (!shape) throw std::invalid_argument("invalid OFDM shape");
    return phy::ofdmTables(*shape);
}

std::vector<float> tapsFor(const phy::OfdmGeometry& geometry) {
    auto taps = tx::bandFilterTaps(tx::ofdmBand(geometry, tx::ofdmChirp(geometry)));
    if (!taps) throw std::runtime_error("cannot design TX filter");
    return std::move(*taps);
}

}  // namespace

Runner::Runner(const Setup& setup)
    : setup_(setup),
      tables_(tablesFor(setup)),
      codec_(codeFor(setup.rung)),
      taps_(tapsFor(setup.geometry)),
      front_(setup.geometry) {}

Arm Runner::read(std::span<const dsp::Complex> stream, const Truth& truth,
                 std::span<const Lock> locks) {
    if (locks.empty()) return score(truth, locks, {});
    const double start = cpuSeconds();
    const rx::OfdmCandidate candidate{&tables_, &codec_};
    const auto crc = [key = checkKey()](std::span<const std::uint8_t> info) {
        return wire::infoBlockAccepts(info, &key);
    };
    rx::OfdmFrameReader reader(front_, std::span(&candidate, 1), locks.front().origin, crc);
    const auto decision = reader.finish(stream, 0);
    const double seconds = cpuSeconds() - start;
    Arm arm = score(truth, locks, decision);
    arm.seconds = seconds;
    return arm;
}

Trial Runner::run(std::uint64_t seed, double snr_db) {
    const sim::Random random(seed);
    const auto block = blockFor(codec_, random.child("data"));
    std::vector<std::uint8_t> air(codec_.spec().air_bits / 8);
    codec_.encode(block, air);
    const auto job = tx::ofdmKeyDown(tables_, air, setup_.order, {1.0, setup_.control, taps_});
    const double sigma = sim::noiseSigmaForSnr(snr_db, 1.0);
    const Recording recording = render(setup_, job, sigma, random);
    const double rho = 1.0 + setup_.clock_ppm * 1e-6;
    const auto known = originOf(setup_.geometry, recording.frame, rho, setup_.dial_hz / rho);
    const auto spacing =
        static_cast<double>(sync::sweepSpacingSamples(tx::ofdmChirp(setup_.geometry)));
    const Truth truth{{known, setup_.order},
                      block,
                      static_cast<double>(setup_.geometry.cp_samples) * rho,
                      spacing * rho,
                      spacing * (rho - 1.0)};
    const double start = cpuSeconds();
    const auto locks = acquire(recording, setup_.geometry);
    const double search = cpuSeconds() - start;
    Arm acquired = read(recording.analytic, truth, locks);
    acquired.seconds += search;
    const Arm handed = read(recording.analytic, truth, std::span(&truth.sent, 1));
    return {acquired, handed, extras(truth, locks), dataSnr(tables_, air, job, sigma)};
}

}  // namespace ultra::synccost
