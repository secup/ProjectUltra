// Frame error rates on BPSK over AWGN against measured bounds. Eb/N0 is per information bit (the
// CRC included). Each bound sits beyond the measured rate by several standard errors of the frame
// count, so a seed's luck cannot fail it while a lost decibel does.

#include <cstdint>
#include <vector>

#include "check.hpp"
#include "codec_support.hpp"
#include "fec/codec.hpp"

namespace ultra::fec {

namespace {

struct Trial {
    CodeSpec spec;
    double ebn0_db;
    int frames;
    std::uint64_t seed;
    KnownPrefix known = {};
};

// Frames the decoder failed to return exactly, out of trial.frames.
int failures(const Trial& trial) {
    Codec codec(trial.spec);
    test::Gaussian source(trial.seed);
    std::vector<std::uint8_t> block(trial.spec.info_bits / 8);
    std::vector<std::uint8_t> air(trial.spec.air_bits / 8);
    std::vector<std::uint8_t> info(block.size());
    int failed = 0;
    for (int f = 0; f < trial.frames; ++f) {
        for (auto& b : block)
            b = source.byte();
        for (std::size_t i = 0; i < trial.known.bits / 8; ++i)
            block[i] = trial.known.bytes[i];
        codec.encode(block, air);
        const auto llrs = test::bpskAwgn(air, trial.spec, trial.ebn0_db, source);
        codec.decode(llrs, test::checkFor(block), info, trial.known);
        failed += info == block ? 0 : 1;
    }
    return failed;
}

}  // namespace

ULTRA_TEST(dataFramesReachTheirWaterfall) {
    // 8 codewords' worth (5184 air bits). Measured: R1/2 about 0 % at 2.0 dB, R3/4 about 1.7 % at
    // 3.8 dB; both near 100 % below the waterfall.
    CHECK(failures({{2592, 5184}, 2.0, 60, 1}) <= 6);
    CHECK(failures({{2592, 5184}, 0.0, 30, 2}) >= 24);
    CHECK(failures({{3888, 5184}, 3.8, 60, 3}) <= 6);
}

ULTRA_TEST(controlFramesMatchTheirMeasurement) {
    // Measured (#42, 4000 frames): the short frame 15 % at 1.0 dB and 0.7 % at 2.0 dB; the robust
    // long frame 8.7 % at 1.0 dB.
    CHECK(failures({{160, 648}, 2.0, 400, 4}) <= 12);
    const int short_at_1db = failures({{160, 648}, 1.0, 400, 5});
    CHECK(short_at_1db >= 30 && short_at_1db <= 90);
    CHECK(failures({{320, 1296}, 1.0, 300, 6}) <= 45);
}

ULTRA_TEST(aKnownPrefixLowersTheErrorRate) {
    // The descriptor's 72 known bits of a 160-bit block: the same frames, decoded with and without.
    const std::vector<std::uint8_t> prefix = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x11};
    const int without = failures({{160, 648}, 0.5, 300, 8, {prefix, 0}});
    const int with = failures({{160, 648}, 0.5, 300, 8, {prefix, 72}});
    CHECK(with < without / 2);
}

}  // namespace ultra::fec
