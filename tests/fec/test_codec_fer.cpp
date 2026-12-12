// Frame error rates on BPSK over AWGN against measured bounds. Eb/N0 is per information bit (the
// CRC included). Each bound sits beyond the measured rate by several standard errors of the frame
// count, so a seed's luck cannot fail it while a lost decibel does.

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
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
        codec.encode(block, air);
        const auto llrs = test::bpskAwgn(air, trial.spec, trial.ebn0_db, source);
        codec.decode(llrs, test::checkFor(block), info);
        failed += info == block ? 0 : 1;
    }
    return failed;
}

struct PairedFailures {
    int without = 0;  // decoded free
    int with = 0;     // decoded with the known bits
};

// Frames whose known bits are `known`'s (the rest random) decoded twice on the same noisy LLRs:
// free, and with the known bits. Paired, the two counts differ by the side information alone.
PairedFailures pairedFailures(const Trial& trial, KnownBits known) {
    Codec codec(trial.spec);
    test::Gaussian source(trial.seed);
    std::vector<std::uint8_t> block(trial.spec.info_bits / 8);
    std::vector<std::uint8_t> air(trial.spec.air_bits / 8);
    std::vector<std::uint8_t> info(block.size());
    PairedFailures failed;
    for (int f = 0; f < trial.frames; ++f) {
        for (std::size_t i = 0; i < block.size(); ++i) {
            const auto random = source.byte();
            block[i] = static_cast<std::uint8_t>((random & ~known.mask[i]) |
                                                 (known.values[i] & known.mask[i]));
        }
        codec.encode(block, air);
        const auto llrs = test::bpskAwgn(air, trial.spec, trial.ebn0_db, source);
        codec.decode(llrs, test::checkFor(block), info);
        failed.without += info == block ? 0 : 1;
        codec.decode(llrs, test::checkFor(block), info, known);
        failed.with += info == block ? 0 : 1;
    }
    return failed;
}

std::size_t knownCount(std::span<const std::uint8_t> mask) {
    std::size_t count = 0;
    for (const std::uint8_t byte : mask)
        count += static_cast<std::size_t>(std::popcount(byte));
    return count;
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

ULTRA_TEST(knownBitsLowerTheErrorRate) {
    // Each frame decoded on the same noisy LLRs free and with what the receiver knows: the
    // descriptor's 72-bit prefix of a 160-bit block, and a ConnectAck awaited by its caller, every
    // byte known but its five field bytes and the CRC's four (248 of 320; the unknown bits random,
    // since fec's check here is the block itself). Measured, 400 frames: the ConnectAck 30 vs 399
    // failures at -1.0 dB, about 2 dB at 10 % FER (2.6 dB at 50 %); the prefix 26 vs 159 at 0.5 dB,
    // about 0.8 dB.
    std::vector<std::uint8_t> values(40);
    for (std::size_t i = 0; i < values.size(); ++i)
        values[i] = static_cast<std::uint8_t>(0x9D * i + 7);
    std::vector<std::uint8_t> prefix(20, 0x00);
    std::fill(prefix.begin(), prefix.begin() + 9, std::uint8_t{0xFF});
    CHECK(knownCount(prefix) == 72);
    const PairedFailures short_frames =
        pairedFailures({{160, 648}, 0.5, 300, 8}, {std::span(values).first(20), prefix});
    CHECK(short_frames.without >= 80 && short_frames.with <= 45);

    std::vector<std::uint8_t> connect_ack(40, 0xFF);
    for (const std::size_t unknown : {19U, 20U, 21U, 22U, 23U, 36U, 37U, 38U, 39U})
        connect_ack[unknown] = 0x00;
    CHECK(knownCount(connect_ack) == 248);
    const PairedFailures long_frames =
        pairedFailures({{320, 1296}, -1.0, 200, 9}, {values, connect_ack});
    CHECK(long_frames.without >= 180 && long_frames.with <= 40);
}

}  // namespace ultra::fec
