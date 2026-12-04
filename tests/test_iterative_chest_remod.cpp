// =============================================================================
// OFDM TX/RX MAPPING ROUND-TRIP (a standing guard on the transmit/receive agreement)
// =============================================================================
//
// Pins one claim across the whole waveform family:
//
//     encode -> transmit -> decode -> re-encode -> re-modulate  ==  the original X
//
// If that is off by one bit, one code permutation, one pad byte, one carrier
// rotation or one CarrierLDPC decision, the transmitter and the receiver disagree
// about the mapping (interleavers, PRBS pad, CarrierLDPC eligibility, pilot
// rotation) in a way parity gating cannot catch: the bits are right and the
// MAPPING is wrong.
//
// Written for the post-FEC data-aided channel estimator (ULTRA_ITERATIVE_CHEST,
// deleted 2026-12-04), which formed H = Y/X from a re-modulated verified frame; the
// round trip is kept for the mapping agreement it pins. The re-modulation is the
// production modulate() of a second (receive-side) waveform object.
//
// The comparison is EXACT complex equality, not a tolerance: both sides run the very
// same mapBits() on the very same floats, so any difference at all is a bug rather
// than a numerical question.
//
// The frame is the production OFDM DATA frame: ONE turbo codeword over cw x 648 air bits
// (encodeTurboFixedFrame, the only OFDM data-frame code since 2026-12-04).
//
// Coverage is the whole waveform family, not the 16QAM cell that motivated the work
// (CLAUDE.md adaptivity rule; BUG-8PSK-001 is what a modulation-specific path costs):
//   {QPSK, 8PSK, 16QAM} x {R1/2, R2/3, R3/4} x {1, 2, 4, 8 codewords}
//   x {CarrierLDPC on/off}
//   x {full payload, short payload (exercises the PRBS pad regeneration)}
//
// A negative case proves the test has teeth.

#include "waveform/ofdm_chirp_waveform.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/types.hpp"
#include "ultra/ofdm_link_adaptation.hpp"

#include <cstdint>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

int tests_passed = 0;
int tests_failed = 0;

#define TEST(name)                              \
    std::cout << "Testing " << name << "... "; \
    try

#define PASS()          \
    std::cout << "PASS\n"; \
    ++tests_passed

#define FAIL(msg)                        \
    std::cout << "FAIL: " << msg << "\n"; \
    ++tests_failed

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

// Production wideband OFDM_CHIRP geometry (59 carriers / FFT 1024), which is also
// what makes the CarrierLDPC plumbing eligible.
ModemConfig makeConfig(Modulation mod, CodeRate rate) {
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.cp_mode = CyclicPrefixMode::MEDIUM;  // production; the grid is CP-independent
    cfg.symbol_guard = 0;
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    return cfg;
}

std::vector<float> bytesToSoftBits(const Bytes& encoded) {
    std::vector<float> soft;
    soft.reserve(encoded.size() * 8);
    for (uint8_t byte : encoded) {
        for (int b = 7; b >= 0; --b) {
            soft.push_back(((byte >> b) & 1) ? -5.0f : 5.0f);
        }
    }
    return soft;
}

const char* modName(Modulation m) {
    switch (m) {
        case Modulation::QPSK: return "QPSK";
        case Modulation::QAM8: return "8PSK";
        case Modulation::QAM16: return "16QAM";
        default: return "?";
    }
}

const char* rateName(CodeRate r) {
    switch (r) {
        case CodeRate::R1_2: return "R1/2";
        case CodeRate::R2_3: return "R2/3";
        case CodeRate::R3_4: return "R3/4";
        default: return "?";
    }
}

// Replay the production transmit chain on already-encoded air bytes and return the
// data-carrier constellation grid it produced (symbol-major, captured before the IFFT).
// The same modulate() the sender ran: CarrierLDPC eligibility, carrier mask,
// scattered-pilot rotation and mapBits() cannot drift from the transmitter.
Symbol remodulate(OFDMChirpWaveform& w, const Bytes& encoded_air_bytes) {
    (void)w.modulate(encoded_air_bytes);
    return w.getLastDataCarrierSymbolsForTesting();
}

// The receiver derives its data-carrier count exactly this way
// (streaming_decoder.cpp:893), and the waveform reconfigures pilot spacing per code
// rate in configure(), so this must be read AFTER configure().
size_t dataCarriers(const OFDMChirpWaveform& w) {
    const ModemConfig& cfg = w.getConfig();
    return static_cast<size_t>(ofdm_link_adaptation::dataCarrierCount(
        static_cast<int>(cfg.num_carriers), cfg.use_pilots,
        static_cast<int>(cfg.pilot_spacing)));
}

struct Case {
    Modulation mod;
    CodeRate rate;
    int cw_count;
    bool carrier_ldpc;
    bool short_payload;
};

std::string describe(const Case& c) {
    std::ostringstream os;
    os << modName(c.mod) << " " << rateName(c.rate) << " cw=" << c.cw_count
       << " carrier_ldpc=" << (c.carrier_ldpc ? 1 : 0)
       << " payload=" << (c.short_payload ? "short" : "full");
    return os.str();
}

// Build a real DataFrame sized for this rung, serialise it, and return the bytes
// the transmitter would hand to encodeTurboFixedFrame().
Bytes buildFrameBytes(const Case& c, std::mt19937& rng) {
    const size_t capacity = v2::ofdmFixedFrameInfoBytes(c.rate, c.cw_count);
    require(capacity > v2::DataFrame::HEADER_SIZE + v2::DataFrame::CRC_SIZE,
            "rung capacity too small for a data frame");
    const size_t max_payload =
        capacity - v2::DataFrame::HEADER_SIZE - v2::DataFrame::CRC_SIZE;
    // A SHORT payload leaves the encoder to regenerate the deterministic PRBS pad on
    // both passes — the single most likely place for a re-encode to diverge.
    const size_t payload_len = c.short_payload ? (max_payload / 4 + 1) : max_payload;

    Bytes payload(payload_len);
    std::uniform_int_distribution<int> byte_dist(0, 255);
    for (auto& b : payload) b = static_cast<uint8_t>(byte_dist(rng));

    v2::DataFrame frame;
    frame.type = v2::FrameType::DATA;
    frame.seq = 7;
    frame.src_hash = 0x0A0B0C;
    frame.dst_hash = 0x010203;
    frame.total_cw = static_cast<uint8_t>(c.cw_count);
    frame.payload_len = static_cast<uint16_t>(payload.size());
    frame.payload = payload;
    return frame.serialize();
}

// One full round trip. Returns the number of data-carrier symbols compared.
size_t runRoundTrip(const Case& c, std::mt19937& rng) {
    const ModemConfig cfg = makeConfig(c.mod, c.rate);

    OFDMChirpWaveform tx(cfg);
    tx.configure(c.mod, c.rate);
    tx.setCarrierLdpcInterleaverEnabled(c.carrier_ldpc);

    OFDMChirpWaveform rx(cfg);
    rx.configure(c.mod, c.rate);
    rx.setCarrierLdpcInterleaverEnabled(c.carrier_ldpc);

    const size_t data_carriers = dataCarriers(tx);
    require(data_carriers > 0, "no data carriers");

    // ---- TRANSMIT ----------------------------------------------------------
    const Bytes frame_bytes = buildFrameBytes(c, rng);
    const Bytes encoded = v2::encodeTurboFixedFrame(frame_bytes, c.rate, c.cw_count);
    require(!encoded.empty(), "encodeTurboFixedFrame produced nothing");
    (void)tx.modulate(encoded);
    const Symbol tx_grid = tx.getLastDataCarrierSymbolsForTesting();
    require(!tx_grid.empty(), "transmit produced an empty data-carrier grid");
    require(tx_grid.size() % data_carriers == 0,
            "transmit grid is not symbol-aligned");

    // ---- RECEIVE (noiseless LLRs — this test is about the MAPPING, not the PHY) --
    auto status = v2::decodeTurboFixedFrame(bytesToSoftBits(encoded), c.rate, c.cw_count);
    require(status.allSuccess(), "noiseless decode failed");
    require(!status.usedAnyPerturbation(), "noiseless decode needed perturbation");

    const Bytes reassembled = status.reassemble();
    require(!reassembled.empty(), "reassemble() returned nothing");
    require(reassembled == frame_bytes,
            "reassembled frame bytes differ from the transmitted frame bytes");

    // ---- RE-ENCODE + RE-MODULATE --------------------------------------------
    const Bytes re_encoded = v2::encodeTurboFixedFrame(reassembled, c.rate, c.cw_count);
    require(re_encoded == encoded,
            "re-encoded air bytes differ from the transmitted air bytes");

    const Symbol rx_grid = remodulate(rx, re_encoded);
    require(rx_grid.size() == tx_grid.size(),
            "re-modulated grid has a different symbol count");
    for (size_t i = 0; i < tx_grid.size(); ++i) {
        if (!(rx_grid[i] == tx_grid[i])) {
            std::ostringstream os;
            os << "re-modulated X differs at flat index " << i << " (symbol "
               << (i / data_carriers) << ", data carrier " << (i % data_carriers)
               << "): tx=(" << tx_grid[i].real() << "," << tx_grid[i].imag()
               << ") rx=(" << rx_grid[i].real() << "," << rx_grid[i].imag() << ")";
            throw std::runtime_error(os.str());
        }
    }
    return tx_grid.size();
}

}  // namespace

int main() {
    std::cout << "=== OFDM TX/RX re-modulation round-trip ===\n\n";

    // -------------------------------------------------------------------------
    // 1. The family sweep (the adaptivity gate: a 16QAM-only check would be
    //    BUG-8PSK-001 all over again).
    // -------------------------------------------------------------------------
    {
        std::mt19937 rng(20260728u);
        size_t case_count = 0;
        size_t symbols_compared = 0;
        std::string failure;

        TEST("round-trip is bit-exact across mod x rate x cw x interleavers") {
            for (Modulation mod : {Modulation::QPSK, Modulation::QAM8, Modulation::QAM16}) {
                for (CodeRate rate : {CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4}) {
                    for (int cw : {1, 2, 4, 8}) {
                        for (bool carrier_ldpc : {false, true}) {
                            for (bool short_payload : {false, true}) {
                                Case c{mod, rate, cw, carrier_ldpc, short_payload};
                                try {
                                    symbols_compared += runRoundTrip(c, rng);
                                    ++case_count;
                                } catch (const std::exception& e) {
                                    failure = describe(c) + ": " + e.what();
                                    throw std::runtime_error(failure);
                                }
                            }
                        }
                    }
                }
            }
            // 3 modulations x 3 rates x 4 codeword counts x CarrierLDPC x payload length.
            require(case_count == 3 * 3 * 4 * 2 * 2, "sweep did not cover every case");
            std::cout << "(" << case_count << " cases, " << symbols_compared
                      << " carrier symbols) ";
            PASS();
        } catch (const std::exception& e) {
            FAIL(e.what());
        }
    }

    // -------------------------------------------------------------------------
    // 2. NEGATIVE CONTROL. Corrupt one information byte and the reconstruction must
    //    differ. Without this the sweep above could be passing vacuously.
    // -------------------------------------------------------------------------
    TEST("a single corrupted information byte changes the re-modulated X") {
        const Case c{Modulation::QAM16, CodeRate::R2_3, 4, false, false};
        const ModemConfig cfg = makeConfig(c.mod, c.rate);
        OFDMChirpWaveform tx(cfg);
        tx.configure(c.mod, c.rate);

        std::mt19937 rng(4242u);
        Bytes frame_bytes = buildFrameBytes(c, rng);
        const Bytes encoded = v2::encodeTurboFixedFrame(frame_bytes, c.rate, c.cw_count);
        (void)tx.modulate(encoded);
        const Symbol tx_grid = tx.getLastDataCarrierSymbolsForTesting();

        Bytes corrupted = frame_bytes;
        require(corrupted.size() > 40, "frame too small to corrupt meaningfully");
        corrupted[40] = static_cast<uint8_t>(corrupted[40] ^ 0x01u);
        const Bytes bad_encoded = v2::encodeTurboFixedFrame(corrupted, c.rate, c.cw_count);
        require(bad_encoded != encoded, "corruption did not change the air bytes");

        OFDMChirpWaveform rx(cfg);
        rx.configure(c.mod, c.rate);
        const Symbol bad_grid = remodulate(rx, bad_encoded);
        require(bad_grid.size() == tx_grid.size(), "grid size changed unexpectedly");
        bool differs = false;
        for (size_t i = 0; i < tx_grid.size() && !differs; ++i) {
            differs = !(bad_grid[i] == tx_grid[i]);
        }
        require(differs, "a corrupted frame re-modulated to the SAME X — the "
                         "round-trip check has no teeth");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }

    std::cout << "\n=== " << tests_passed << " passed, " << tests_failed
              << " failed ===\n";
    return tests_failed == 0 ? 0 : 1;
}
