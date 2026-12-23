#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/bits.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "phy/spread.hpp"
#include "phy/spread_trial.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::tx {
namespace {

using Word = std::array<std::uint8_t, 25>;

// Independent words from solving the zero-syndrome equations at consecutive powers of
// alpha, starting at alpha^1 in GF(16) modulo x^4 + x + 1, then adding the role's
// generator (0x1793CAC for call, 0x1B4621 for answer). Hash 0x123456, class 7.
// Each nibble v sends parity(v & j) for j = 1..14, MSB first. The last four buffer
// bits stay zero and take no time on the air.
constexpr Word kCall{0xAA, 0xA9, 0x99, 0x9C, 0xCC, 0xC7, 0x87, 0xB4, 0xB5, 0xE1, 0xED, 0x2D, 0x2A,
                     0xAA, 0xAA, 0xAA, 0xAA, 0xA0, 0x1F, 0xF3, 0x33, 0x66, 0x65, 0xE6, 0x10};
constexpr Word kAnswer224{0xAA, 0xA9, 0x99, 0x9C, 0xCC, 0xC7, 0x87, 0xB4, 0xB5,
                          0xE1, 0xED, 0x2D, 0x2A, 0xAA, 0x00, 0x01, 0x9E, 0x61,
                          0xFE, 0x2D, 0x2D, 0x00, 0x03, 0x4C, 0xB0};
constexpr Word kAnswer336{0xAA, 0xA9, 0x99, 0x9C, 0xCC, 0xC7, 0x87, 0xB4, 0xB5,
                          0xE1, 0xED, 0x2D, 0x19, 0x99, 0xAB, 0x55, 0x99, 0x9A,
                          0xB5, 0x59, 0x99, 0xB5, 0x48, 0x07, 0xF0};

// A signature is one ordinary control key-down. The chirp's closing gap holds
// peak control's lead-in. No extra slot or gap separates the chirp and payload.
void checkAudio(const TxFrame& frame, const Word& expected) {
    constexpr std::size_t kBits = 196;
    constexpr double kPeak = phy::test::kSpreadAmplitude;
    CHECK(frame.modulation == Modulation::Spread && frame.air_bits == kBits);
    CHECK(std::ranges::equal(frame.air, expected));
    if (frame.modulation != Modulation::Spread || frame.air_bits != kBits ||
        !std::ranges::equal(frame.air, expected))
        return;
    TxJob job{};
    job.frames.push_back(frame);
    auto audio = renderJob(job, kPeak, 0);
    const auto chirp = sync::dualChirp(sync::kWideChirp, kPeak, sync::ChirpOrder::UpDown);
    CHECK(audio.size() ==
          chirp.size() + 14 * phy::kWideSpread.blockSamples() + kPeakControlTailSamples);
    CHECK(audio.size() == 101'632);
    if (audio.size() < chirp.size()) return;
    CHECK(std::equal(chirp.begin(), chirp.end() - kPeakControlTailSamples, audio.begin()));

    // Give the reader the chirp time and carrier. This checks the rendered spread
    // word through a high-SNR path, independently of the signature acceptance test.
    const auto heard = phy::test::receiveSpread(std::move(audio), {.snr_db = 25.0}, 71);
    const phy::RobustFrameRead read{.first = heard.first + static_cast<double>(chirp.size()),
                                    .cfo_hz = heard.cfo_hz};
    phy::SpreadDemodulator reader(phy::kWideSpread, kBits);
    std::array<float, kBits> llrs{};
    reader.demodulate(read, heard.analytic, llrs);
    CHECK(phy::test::acquiredPaths(kBits, read, heard.analytic).significant);
    for (std::size_t bit = 0; bit < kBits; ++bit) {
        const bool one = bitOf(expected, bit) != 0;
        CHECK(std::isfinite(llrs[bit]) && (one ? llrs[bit] < 0 : llrs[bit] > 0));
    }
}

using wire::ControlCode;
using wire::Signature;
using wire::SignatureKind;

constexpr wire::StationHash kStation{0x123456};

void checkSignature(const Signature& signature, const Word& expected) {
    const auto frame = signatureTxFrame(signature);
    CHECK(frame.has_value());
    if (!frame) return;
    CHECK(signatureSamples(Band::Wide, signature.kind) == 101'632);
    checkAudio(*frame, expected);
}
}  // namespace

ULTRA_TEST(theCallAndBothAnswersSurviveTheSpreadAudioPath) {
    checkSignature({SignatureKind::Call, kStation, 7, std::nullopt}, kCall);
    checkSignature({SignatureKind::Answer, kStation, 7, ControlCode::Bits224}, kAnswer224);
    checkSignature({SignatureKind::Answer, kStation, 7, ControlCode::Bits336}, kAnswer336);
}

ULTRA_TEST(aMalformedSignatureCannotReachTheAir) {
    for (const auto station :
         {wire::kNoStation, wire::kEveryStation, wire::StationHash{0x1000000}}) {
        CHECK(!signatureTxFrame({SignatureKind::Call, station, 0, std::nullopt}));
        CHECK(!signatureTxFrame({SignatureKind::Answer, station, 0, ControlCode::Bits224}));
    }
    CHECK(!signatureTxFrame({SignatureKind::Call, kStation, 16, std::nullopt}));
    CHECK(!signatureTxFrame({SignatureKind::Answer, kStation, 16, ControlCode::Bits336}));
    CHECK(!signatureTxFrame({SignatureKind::Call, kStation, 3, ControlCode::Bits224}));
    CHECK(!signatureTxFrame({SignatureKind::Answer, kStation, 3, std::nullopt}));
    CHECK(!signatureTxFrame({SignatureKind::Answer, kStation, 3, static_cast<ControlCode>(3)}));
    CHECK(!signatureTxFrame({static_cast<SignatureKind>(99), kStation, 3, std::nullopt}));
}

ULTRA_TEST(aCallCannotMasqueradeAsAnAnswerForTheSameStation) {
    // The first check symbol of the unshifted call here is 1, exactly the
    // answer's choice. The two systematic RS codes alone give the same word.
    constexpr wire::StationHash kPeer{0xABCDEF};
    const auto call = signatureTxFrame({SignatureKind::Call, kPeer, 3, std::nullopt});
    const auto answer = signatureTxFrame({SignatureKind::Answer, kPeer, 3, ControlCode::Bits224});
    CHECK(call && answer);
    if (!call || !answer) return;
    CHECK(call->air.size() == 25 && answer->air.size() == 25);
    if (call->air.size() != 25 || answer->air.size() != 25) return;
    int distance = 0;
    for (std::size_t i = 0; i < call->air.size(); ++i)
        distance += std::popcount(static_cast<unsigned>(call->air[i] ^ answer->air[i]));
    // Six distinct GF(16) symbols, each separated by at least seven inner bits.
    CHECK(distance >= 6 * 7);
}

}  // namespace ultra::tx
