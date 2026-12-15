// Today's tone ACK (phy::ackModulate, 12 Costas sync symbols then the coded bits on 16-FSK, peak
// controlled as tx::renderAck does) received by the production rx::AckReceiver under the window
// and check link gives it. air_bits 240 is today's ACK; more coded bits make it longer (the
// energy route), up to the turbo code's 6 k + 12 = 348 (344 whole bytes).

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "ack_study.hpp"
#include "base/rung.hpp"
#include "fec/codec.hpp"
#include "phy/ack_tone.hpp"
#include "rx/ack_receiver.hpp"
#include "tx/peak_control.hpp"
#include "tx/robust_frame.hpp"

namespace ackstudy {

namespace {

class ToneAck final : public AckWave {
   public:
    explicit ToneAck(const WaveOptions& o) : spec_{.info_bits = kInfoBits, .air_bits = o.air_bits} {
        if (!ultra::fec::isValid(spec_) || spec_.air_bits % 4 != 0)
            throw std::invalid_argument("tone: air bits must make whole 16-FSK symbols and a valid code");
    }
    std::string name() const override {
        return "tone ACK 12 sync + " + std::to_string(spec_.air_bits / 4) + " 16-FSK symbols (56/" +
               std::to_string(spec_.air_bits) + ")";
    }
    std::size_t airBits() const override { return spec_.air_bits; }
    double bodySeconds() const override {
        return static_cast<double>(ultra::phy::ackSamples(spec_.air_bits)) / kFs;
    }
    std::vector<float> body(std::span<const std::uint8_t> block) const override {
        std::vector<std::uint8_t> air(spec_.air_bits / 8);
        ultra::fec::Codec(spec_).encode(block, air);
        std::vector<float> tones;
        ultra::phy::ackModulate(unpackBits(air, spec_.air_bits), 1.0, tones);
        return tones;
    }
    std::vector<float> keyed(std::span<const std::uint8_t> block, std::size_t* lead) const override {
        const ultra::tx::Controlled c = ultra::tx::controlPeak(
            body(block), ultra::tx::robustPeakControl(ultra::Modulation::Fsk16), kPeak);
        *lead = c.lead;
        return c.samples;
    }
    Decision receive(const Heard& heard, Check& check) const override {
        const auto t0 = std::chrono::steady_clock::now();
        ultra::rx::AckReceiver receiver(spec_);
        receiver.expect({.from = heard.window_from,
                         .to = heard.window_to,
                         .cfo_hz = heard.session_cfo_hz,
                         .accepts = [&check](std::span<const std::uint8_t> b) { return check(b); }});
        std::vector<ultra::rx::AckEvent> events;
        constexpr std::size_t kPush = 480;  // a card period at a time, as the station feeds it
        for (std::size_t at = 0; at < heard.audio.size() && events.empty(); at += kPush) {
            const std::size_t n = std::min(kPush, heard.audio.size() - at);
            receiver.push(std::span(heard.audio).subspan(at, n), events);
        }
        if (events.size() != 1) throw std::runtime_error("tone: the window gave no single event");
        const ultra::rx::AckEvent& e = events.front();
        if (std::getenv("ACK_DEBUG") != nullptr)
            std::fprintf(stderr,
                         "tone: window [%lld, %lld] true start %.1f (%.1f into it); event start %lld (%+.1f) sync %.1f "
                         "carrier %.1f dB early %d attempts %zu decoded %d\n",
                         static_cast<long long>(heard.window_from), static_cast<long long>(heard.window_to),
                         heard.true_start, heard.true_start - static_cast<double>(heard.window_from),
                         static_cast<long long>(e.start), static_cast<double>(e.start) - heard.true_start, e.sync,
                         e.carrier_snr_db, e.early ? 1 : 0, e.attempts, e.decoded ? 1 : 0);
        Decision d;
        d.accepted = e.decoded;
        d.block = e.info;
        d.start = static_cast<double>(e.start);
        d.timed = true;
        d.candidates = 1;
        d.decodes = static_cast<int>(e.attempts);
        d.cfo_hz = heard.session_cfo_hz;
        d.rx_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return d;
    }

   private:
    ultra::fec::CodeSpec spec_;
};

}  // namespace

std::unique_ptr<AckWave> makeToneAck(const WaveOptions& options) {
    return std::make_unique<ToneAck>(options);
}

}  // namespace ackstudy
