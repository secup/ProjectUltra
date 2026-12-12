#include <iostream>
#include <array>
#include <cassert>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "ultra/fec.hpp"
#include "../src/fec/ldpc_codec.hpp"
#include "../src/protocol/frame_v2.hpp"
#include "../src/wire/connect_ack_tone.hpp"
#include "../src/protocol/connection_policy_selection.hpp"
#include "../src/waveform/tone_burst_ack/tone_burst_payload.hpp"
#include "gui/modem/frame_decoder.hpp"
#include "env_compat.hpp"
#include "fec/codec_factory.hpp"

using namespace ultra::protocol;
using namespace ultra::protocol::v2;
using ultra::Bytes;
using ultra::CodeRate;
using ultra::Modulation;

int tests_passed = 0;
int tests_failed = 0;

#define TEST(name) \
    std::cout << "Testing " << name << "... "; \
    try

#define PASS() \
    std::cout << "PASS\n"; \
    tests_passed++;

#define FAIL(msg) \
    std::cout << "FAIL: " << msg << "\n"; \
    tests_failed++;

static std::vector<float> bytesToSoftBits(const Bytes& encoded) {
    std::vector<float> soft_bits;
    soft_bits.reserve(encoded.size() * 8);
    for (uint8_t byte : encoded) {
        for (int b = 7; b >= 0; --b) {
            int bit = (byte >> b) & 1;
            soft_bits.push_back(bit ? -5.0f : 5.0f);
        }
    }
    return soft_bits;
}

// Decode each codeword on its own the way the receiver does - StreamingDecoder's frame codec (the
// LDPC codec behind the control-frame unwhitening, R1/4), each codeword's info bytes cut to the
// rate's codeword payload - into a CodewordStatus.
static CodewordStatus decodeEachCodeword(const std::vector<std::vector<float>>& soft_bits) {
    auto codec = ultra::gui::withControlUnwhitening(
        ultra::fec::CodecFactory::create(ultra::fec::CodecType::LDPC, CodeRate::R1_4));
    const size_t bytes_per_cw = getBytesPerCodeword(CodeRate::R1_4);
    CodewordStatus status;
    for (const auto& cw : soft_bits) {
        auto [ok, data] = codec->decode(cw);
        ok = ok && data.size() >= bytes_per_cw;
        if (ok) data.resize(bytes_per_cw);
        status.decoded.push_back(ok);
        status.data.push_back(ok ? std::move(data) : Bytes{});
    }
    return status;
}

static uint64_t activeMaskWithErased(std::initializer_list<uint8_t> erased_carriers) {
    uint64_t active = PHYMaskHeader::ACTIVE_CARRIER_MASK;
    for (uint8_t carrier : erased_carriers) {
        active &= ~(uint64_t{1} << carrier);
    }
    return active;
}

static PHYMaskHeader makeValidPHYMaskHeader(uint64_t active_mask, uint8_t mask_count) {
    PHYMaskHeader h;
    h.payload_profile = PHYMaskHeader::packPayloadProfile(4, 1, 1);
    h.mask_count = mask_count;
    h.active_mask = active_mask;
    return h;
}

void test_callsign_hashing() {
    TEST("callsign hashing") {
        // Hash should be deterministic
        uint32_t h1 = hashCallsign("VA2MVR");
        uint32_t h2 = hashCallsign("VA2MVR");
        assert(h1 == h2);

        // Case insensitive
        uint32_t h3 = hashCallsign("va2mvr");
        assert(h1 == h3);

        // Different callsigns should (usually) have different hashes
        uint32_t h4 = hashCallsign("W1AW");
        assert(h1 != h4);

        // Hash should be 24 bits
        assert(h1 <= 0xFFFFFF);
        assert(h4 <= 0xFFFFFF);

        // Test broadcast hash
        uint32_t hb = hashCallsign("CQ");
        assert(hb <= 0xFFFFFF);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_callsign_validation() {
    TEST("callsign validation") {
        assert(sanitizeCallsign("va2mvr/p!?") == "VA2MVR/P");
        assert(sanitizeCallsign("w1aw") == "W1AW");
        assert(isValidCallsign("W1AW"));
        assert(isValidCallsign("VA2MVR/P"));
        assert(!isValidCallsign("AB"));
        assert(!isValidCallsign("TOO-LONG-CALL"));
        assert(!isValidCallsign("BAD?"));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_channel_report_and_quantizers() {
    TEST("channel report and scalar quantizers") {
        ChannelReport report;
        report.snr_db = 12.3f;
        report.delay_spread_ms = 2.4f;
        report.doppler_spread_hz = 1.2f;
        report.recommended_mode = WaveformMode::OFDM_CHIRP;
        report.capabilities = ModeCapabilities::OFDM_CHIRP | ModeCapabilities::MC_DPSK;

        auto encoded = report.encode();
        assert(encoded.size() == 5);
        auto decoded = ChannelReport::decode(encoded);
        assert(std::abs(decoded.snr_db - 12.2f) < 0.001f);
        assert(std::abs(decoded.delay_spread_ms - 2.4f) < 0.001f);
        assert(std::abs(decoded.doppler_spread_hz - 1.2f) < 0.001f);
        assert(decoded.recommended_mode == WaveformMode::OFDM_CHIRP);
        assert(decoded.capabilities == report.capabilities);

        assert(encodeSNR(-99.0f) == 0);
        assert(std::abs(decodeSNR(0) - kSnrByteFloorDb) < 0.001f);  // -20 dB
        assert(encodeSNR(99.0f) == 255);
        assert(std::abs(decodeSNR(encodeSNR(15.25f)) - 15.25f) < 0.001f);

        assert(encodeFadingIndex(-0.1f) == 0);
        assert(decodeFadingIndex(0) < 0.0f);
        assert(std::abs(decodeFadingIndex(encodeFadingIndex(0.62f)) - 0.62f) < 0.001f);
        assert(encodeFadingIndex(99.0f) == 255);
        assert(std::abs(decodeFadingIndex(255) - 2.54f) < 0.001f);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_control_frame_size() {
    TEST("control frame size = 20 bytes") {
        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        auto serialized = ctrl.serialize();

        // Must be exactly 20 bytes (1 codeword)
        assert(serialized.size() == 20);
        assert(serialized.size() == ControlFrame::SIZE);
        assert(serialized.size() == BYTES_PER_CODEWORD);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_control_frame_roundtrip() {
    TEST("control frame serialize/deserialize roundtrip") {
        auto original = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        original.seq = 1234;

        auto serialized = original.serialize();
        auto parsed = ControlFrame::deserialize(serialized);

        assert(parsed.has_value());
        assert(parsed->type == original.type);
        assert(parsed->flags == original.flags);
        assert(parsed->seq == original.seq);
        assert(parsed->src_hash == original.src_hash);
        assert(parsed->dst_hash == original.dst_hash);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_burst_header_roundtrip() {
    TEST("burst header descriptor roundtrip (declares group decode params)") {
        auto original = ControlFrame::makeBurstHeader(
            "VA2MVR", "W1AW", 7, /*group_size=*/8, /*cw_per_frame=*/8,
            Modulation::QPSK, CodeRate::R3_4,
            ControlFrame::BURST_FLAG_CARRIER_LDPC |
                ControlFrame::BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR);

        auto serialized = original.serialize();
        auto parsed = ControlFrame::deserialize(serialized);

        assert(parsed.has_value());
        assert(parsed->type == FrameType::BURST_HEADER);
        auto info = parsed->getBurstHeaderInfo();
        assert(info.group_size == 8);
        assert(info.cw_per_frame == 8);
        assert(info.modulation == Modulation::QPSK);
        assert(info.code_rate == CodeRate::R3_4);
        assert(info.carrier_ldpc == true);
        assert(info.current_group_full_anchor == true);

        // Flags-off variant must read back false.
        auto plain = ControlFrame::makeBurstHeader("VA2MVR", "W1AW", 0, 4, 4,
                                                   Modulation::DQPSK, CodeRate::R1_2, 0);
        auto plain_info = ControlFrame::deserialize(plain.serialize())->getBurstHeaderInfo();
        assert(!plain_info.carrier_ldpc);
        assert(!plain_info.current_group_full_anchor);
        assert(plain_info.group_size == 4 && plain_info.cw_per_frame == 4);

        // payload[5] carries the data group's lifting Z, always 27.
        assert(plain.payload[5] == 27);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_control_frame_crc() {
    TEST("control frame CRC validation") {
        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        auto serialized = ctrl.serialize();

        // Valid CRC should parse
        auto valid = ControlFrame::deserialize(serialized);
        assert(valid.has_value());

        // Corrupt a byte - should fail CRC
        serialized[10] ^= 0xFF;
        auto invalid = ControlFrame::deserialize(serialized);
        assert(!invalid.has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_control_frame_magic() {
    TEST("control frame magic = 0x554C (UL)") {
        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        auto serialized = ctrl.serialize();

        // First two bytes should be "UL"
        assert(serialized[0] == 0x55);  // 'U'
        assert(serialized[1] == 0x4C);  // 'L'

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_roundtrip_patterns() {
    TEST("PHY mask header roundtrip patterns and byte layout") {
        const std::vector<std::pair<uint64_t, uint8_t>> cases = {
            {activeMaskWithErased({17}), 1},
            {activeMaskWithErased({0, 1, 2, 3, 4, 5, 6, 7}), 8},
            {activeMaskWithErased({0, 58}), 2},
        };

        for (const auto& [active_mask, mask_count] : cases) {
            PHYMaskHeader original = makeValidPHYMaskHeader(active_mask, mask_count);
            Bytes encoded = original.serialize();

            assert(encoded.size() == PHYMaskHeader::SIZE);
            assert(encoded[0] == 0x50);
            assert(encoded[1] == 0x4D);
            assert(encoded[2] == 0x11);
            assert(encoded[3] == 0);
            assert(encoded[4] == PHYMaskHeader::packPayloadProfile(4, 1, 1));
            assert(encoded[5] == PHYMaskHeader::INTERLEAVER_CARRIER_LDPC_V1);
            assert(encoded[6] == mask_count);
            assert(encoded[7] == 0);
            for (size_t i = 0; i < sizeof(active_mask); ++i) {
                assert(encoded[8 + i] == static_cast<uint8_t>((active_mask >> (8 * i)) & 0xFF));
            }

            uint16_t crc = ControlFrame::calculateCRC(encoded.data(), 16);
            uint16_t inv_crc = static_cast<uint16_t>(crc ^ 0xFFFF);
            assert(encoded[16] == static_cast<uint8_t>((crc >> 8) & 0xFF));
            assert(encoded[17] == static_cast<uint8_t>(crc & 0xFF));
            assert(encoded[18] == static_cast<uint8_t>((inv_crc >> 8) & 0xFF));
            assert(encoded[19] == static_cast<uint8_t>(inv_crc & 0xFF));

            auto decoded = PHYMaskHeader::deserialize(encoded);
            assert(decoded.has_value());
            assert(decoded->version == original.version);
            assert(decoded->scheme == original.scheme);
            assert(decoded->flags == original.flags);
            assert(decoded->payload_profile == original.payload_profile);
            assert(decoded->payloadCWCount() == 4);
            assert(decoded->payloadModId() == 1);
            assert(decoded->payloadRateId() == 1);
            assert(decoded->interleaver_id == original.interleaver_id);
            assert(decoded->mask_count == original.mask_count);
            assert(decoded->reserved == original.reserved);
            assert(decoded->active_mask == original.active_mask);
            assert(decoded->crc16 == crc);
            assert(decoded->inverted_crc16 == inv_crc);
        }

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_crc_tampering() {
    TEST("PHY mask header CRC tampering rejection") {
        PHYMaskHeader h = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        Bytes encoded = h.serialize();
        encoded[8] ^= 0x01;
        assert(!PHYMaskHeader::deserialize(encoded).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_inverted_crc_tampering() {
    TEST("PHY mask header inverted CRC tampering rejection") {
        PHYMaskHeader h = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        Bytes encoded = h.serialize();
        encoded[18] ^= 0x01;
        assert(!PHYMaskHeader::deserialize(encoded).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_unknown_version_scheme() {
    TEST("PHY mask header unknown version, scheme, and interleaver rejection") {
        PHYMaskHeader bad_version = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        bad_version.version = 2;
        assert(!PHYMaskHeader::deserialize(bad_version.serialize()).has_value());

        PHYMaskHeader bad_scheme = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        bad_scheme.scheme = 2;
        assert(!PHYMaskHeader::deserialize(bad_scheme.serialize()).has_value());

        PHYMaskHeader bad_interleaver = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        bad_interleaver.interleaver_id = 1;
        assert(!PHYMaskHeader::deserialize(bad_interleaver.serialize()).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_reserved_rejection() {
    TEST("PHY mask header flags and reserved-field rejection") {
        PHYMaskHeader bad_flags = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        bad_flags.flags = 1;
        assert(!PHYMaskHeader::deserialize(bad_flags.serialize()).has_value());

        PHYMaskHeader bad_reserved = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        bad_reserved.reserved = 1;
        assert(!PHYMaskHeader::deserialize(bad_reserved.serialize()).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_mask_count_mismatch() {
    TEST("PHY mask header mask-count mismatch rejection") {
        PHYMaskHeader h = makeValidPHYMaskHeader(activeMaskWithErased({3, 9}), 3);
        assert(!PHYMaskHeader::deserialize(h.serialize()).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_header_out_of_range_bits() {
    TEST("PHY mask header out-of-range carrier bit rejection") {
        PHYMaskHeader h = makeValidPHYMaskHeader(activeMaskWithErased({17}), 1);
        h.active_mask |= (uint64_t{1} << 59);
        assert(!PHYMaskHeader::deserialize(h.serialize()).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_phy_mask_capability_roundtrip() {
    TEST("PHY mask capability flag roundtrip in CONNECT and CONNECT_ACK") {
        auto connect = ConnectFrame::makeConnect(
            "VA2MVR/P", "W1AW", ModeCapabilities::ALL,
            static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
            static_cast<uint8_t>(Modulation::DQPSK),
            static_cast<uint8_t>(CodeRate::R1_2));

        assert(!hasPhyMaskV1Capability(connect));
        setPhyMaskV1Capability(connect);
        assert(hasPhyMaskV1Capability(connect));

        auto parsed = ConnectFrame::deserialize(connect.serialize());
        assert(parsed.has_value());
        assert(parsed->type == FrameType::CONNECT);
        assert(hasPhyMaskV1Capability(*parsed));
        assert(ultra::protocol::hasPhyMaskV1Capability(parsed->mode_capabilities));
        assert((parsed->mode_capabilities & ModeCapabilities::ALL) == ModeCapabilities::ALL);

        auto ack = ConnectFrame::makeConnectAck("W1AW", "VA2MVR/P",
                                                static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
                                                Modulation::DQPSK, CodeRate::R1_2,
                                                15.25f, 0.62f, 4,
                                                LadderRungId::OFDM_CHIRP);
        setPhyMaskV1Capability(ack);

        auto ack_parsed = ConnectFrame::deserialize(ack.serialize());
        assert(ack_parsed.has_value());
        assert(ack_parsed->type == FrameType::CONNECT_ACK);
        assert(hasPhyMaskV1Capability(*ack_parsed));
        assert(ack_parsed->data_frame_cw_count == 4);
        assert(ack_parsed->ladder_rung_id == LadderRungId::OFDM_CHIRP);
        assert(std::abs(decodeFadingIndex(ack_parsed->mode_capabilities) - 0.62f) < 0.001f);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_connect_frame_roundtrip_and_crc() {
    TEST("connect frame roundtrip and CRC validation") {
        auto connect = ConnectFrame::makeConnect(
            "VA2MVR/P", "W1AW", ModeCapabilities::ALL,
            static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
            static_cast<uint8_t>(Modulation::DQPSK),
            static_cast<uint8_t>(CodeRate::R1_2));

        auto serialized = connect.serialize();
        assert(serialized.size() == DataFrame::HEADER_SIZE + ConnectFrame::PAYLOAD_SIZE + DataFrame::CRC_SIZE);
        // 36 bytes in a fixed 2-codeword R1/4 frame (40 bytes of capacity; the destination
        // callsign is carried as dst_hash only).
        assert(serialized.size() == 34);  // 17 + 15 (call64 8) + 2 (INV-CALLSIGN-CODEC-001)
        assert(serialized.size() <= kConnectFrameCodewords * getBytesPerCodeword(CodeRate::R1_4));
        assert(serialized[12] == kConnectFrameCodewords);

        auto parsed = ConnectFrame::deserialize(serialized);
        assert(parsed.has_value());
        assert(parsed->type == FrameType::CONNECT);
        assert(parsed->getSrcCallsign() == "VA2MVR/P");
        assert(parsed->dst_hash == hashCallsign("W1AW"));
        assert(parsed->src_hash == hashCallsign("VA2MVR/P"));
        assert(parsed->mode_capabilities == ModeCapabilities::ALL);
        assert(parsed->negotiated_mode == static_cast<uint8_t>(WaveformMode::OFDM_CHIRP));
        assert(parsed->initial_modulation == static_cast<uint8_t>(Modulation::DQPSK));
        assert(parsed->initial_code_rate == static_cast<uint8_t>(CodeRate::R1_2));

        auto ack = ConnectFrame::makeConnectAck("W1AW", "VA2MVR/P",
                                                static_cast<uint8_t>(WaveformMode::OFDM_CHIRP),
                                                Modulation::DQPSK, CodeRate::R1_2,
                                                15.25f, 0.62f, 8,
                                                LadderRungId::OFDM_CHIRP);
        ack.tx_release_10ms = 53;  // a 500 ms VOX delay + 30 ms T/R (INV-TX-RELEASE-001)
        auto ack_bytes = ack.serialize();
        auto ack_parsed = ConnectFrame::deserialize(ack_bytes);
        assert(ack_parsed.has_value());
        assert(ack_parsed->tx_release_10ms == 53);
        assert(parsed->tx_release_10ms == 0);
        assert(ack_parsed->type == FrameType::CONNECT_ACK);
        assert(std::abs(decodeSNR(ack_parsed->measured_snr) - 15.25f) < 0.001f);
        assert(std::abs(decodeFadingIndex(ack_parsed->mode_capabilities) - 0.62f) < 0.001f);
        assert(ack_parsed->data_frame_cw_count == 8);
        assert(ack_parsed->ladder_rung_id == LadderRungId::OFDM_CHIRP);

        auto corrupt_header = serialized;
        corrupt_header[5] ^= 0x01;
        assert(!ConnectFrame::deserialize(corrupt_header).has_value());

        auto corrupt_payload = serialized;
        corrupt_payload[DataFrame::HEADER_SIZE] ^= 0x01;
        assert(!ConnectFrame::deserialize(corrupt_payload).has_value());

        auto wrong_type = DataFrame::makeData("VA2MVR", "W1AW", 1, "not a connect").serialize();
        assert(!ConnectFrame::deserialize(wrong_type).has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_ladder_rung_wire_roundtrip() {
    TEST("ladder rung bits in CONNECT_ACK and MODE_CHANGE") {
        auto ack = ConnectFrame::makeConnectAck("W1AW", "VA2MVR/P",
                                                static_cast<uint8_t>(WaveformMode::MC_DPSK),
                                                Modulation::DBPSK, CodeRate::R1_4,
                                                0.0f, 0.20f, 3,
                                                LadderRungId::ROBUST_MID);
        auto ack_parsed = ConnectFrame::deserialize(ack.serialize());
        assert(ack_parsed.has_value());
        assert(ack_parsed->data_frame_cw_count == 3);
        assert(ack_parsed->ladder_rung_id == LadderRungId::ROBUST_MID);

        auto mode = ControlFrame::makeModeChange("W1AW", "VA2MVR/P", 7,
                                                 Modulation::DQPSK, CodeRate::R1_4,
                                                 6.0f, 0.40f,
                                                 ModeChangeReason::CHANNEL_IMPROVED,
                                                 4, LadderRungId::ROBUST);
        auto parsed = ControlFrame::deserialize(mode.serialize());
        assert(parsed.has_value());
        auto info = parsed->getModeChangeInfo();
        assert(info.data_frame_cw_count == 4);
        assert(info.ladder_rung_id == LadderRungId::ROBUST);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_data_frame_codeword_count() {
    TEST("data frame codeword calculation") {
        // Empty payload: header(17) + CRC(2) = 19 bytes = 1 codeword
        assert(DataFrame::calculateCodewords(0) == 1);

        // 3 bytes payload: 17 + 3 + 2 = 22 bytes = 2 codewords
        assert(DataFrame::calculateCodewords(3) == 2);

        // 20 bytes payload: 39 bytes total = CW0(20) + 19 bytes in CW1+ = 3 codewords
        assert(DataFrame::calculateCodewords(20) == 3);

        // 21 bytes payload: 40 bytes total = CW0(20) + 20 bytes in CW1+ = 3 codewords
        assert(DataFrame::calculateCodewords(21) == 3);

        // 23 bytes payload: 42 bytes total = CW0(20) + 22 bytes in CW1+ = 3 codewords
        assert(DataFrame::calculateCodewords(23) == 3);

        // 100 bytes payload: 119 bytes total = CW0(20) + 99 bytes in CW1+ = 7 codewords
        assert(DataFrame::calculateCodewords(100) == 7);

        // 256 bytes payload: 275 bytes total = CW0(20) + 255 bytes in CW1+ = 16 codewords
        assert(DataFrame::calculateCodewords(256) == 16);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_data_frame_roundtrip() {
    TEST("data frame serialize/deserialize roundtrip") {
        std::string message = "Hello, this is a test message from VA2MVR!";
        auto original = DataFrame::makeData("VA2MVR", "W1AW", 42, message);

        auto serialized = original.serialize();
        auto parsed = DataFrame::deserialize(serialized);

        assert(parsed.has_value());
        assert(parsed->type == original.type);
        assert(parsed->seq == original.seq);
        assert(parsed->src_hash == original.src_hash);
        assert(parsed->dst_hash == original.dst_hash);
        assert(parsed->total_cw == original.total_cw);
        assert(parsed->payload_len == original.payload_len);
        assert(parsed->payload == original.payload);
        assert(parsed->payloadAsText() == message);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_data_frame_crc() {
    TEST("data frame CRC validation") {
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 1, "Test data");
        auto serialized = data.serialize();

        // Valid should parse
        auto valid = DataFrame::deserialize(serialized);
        assert(valid.has_value());

        // Corrupt header - should fail header CRC
        auto corrupt_header = serialized;
        corrupt_header[5] ^= 0xFF;
        auto invalid1 = DataFrame::deserialize(corrupt_header);
        assert(!invalid1.has_value());

        // Corrupt payload - should fail frame CRC
        auto corrupt_payload = serialized;
        corrupt_payload[20] ^= 0xFF;
        auto invalid2 = DataFrame::deserialize(corrupt_payload);
        assert(!invalid2.has_value());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_split_into_codewords() {
    TEST("split into codewords") {
        std::string message = "Hello, World!";  // 13 bytes
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 1, message);
        auto serialized = data.serialize();

        // 17 + 13 + 2 = 32 bytes = 2 codewords
        auto codewords = splitIntoCodewords(serialized);
        assert(codewords.size() == 2);
        assert(codewords[0].size() == 20);
        assert(codewords[1].size() == 20);  // Padded

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_reassemble_codewords() {
    TEST("reassemble codewords") {
        std::string message = "Hello, World!";  // 13 bytes
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 1, message);
        auto original = data.serialize();

        // Split and reassemble
        auto codewords = splitIntoCodewords(original);
        auto reassembled = reassembleCodewords(codewords, original.size());

        assert(reassembled == original);

        // Should still parse correctly
        auto parsed = DataFrame::deserialize(reassembled);
        assert(parsed.has_value());
        assert(parsed->payloadAsText() == message);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_malformed_headers_and_status_edges() {
    TEST("malformed headers and CodewordStatus edge cases") {
        assert(!parseHeader(Bytes{}).valid);
        assert(!parseHeader(Bytes{0x55}).valid);

        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW").serialize();
        auto bad_magic = ctrl;
        bad_magic[0] = 0x00;
        assert(!parseHeader(bad_magic).valid);

        auto bad_control_crc = ctrl;
        bad_control_crc[17] ^= 0x01;
        assert(!parseHeader(bad_control_crc).valid);

        auto data = DataFrame::makeData("VA2MVR", "W1AW", 7, "payload").serialize();
        auto bad_header_crc = data;
        bad_header_crc[14] ^= 0x01;
        auto bad_chunks = splitIntoCodewords(bad_header_crc);
        assert(!parseHeader(bad_chunks[0]).valid);

        CodewordStatus empty;
        assert(empty.reassemble().empty());

        CodewordStatus status;
        status.decoded.assign(3, false);
        assert(!status.allSuccess());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_nack_payload() {
    TEST("NACK payload encode/decode") {
        NackPayload original;
        original.frame_seq = 1234;
        original.cw_bitmap = 0b10101010;  // CWs 1,3,5,7 failed

        uint8_t buffer[6];
        original.encode(buffer);

        auto decoded = NackPayload::decode(buffer);
        assert(decoded.frame_seq == original.frame_seq);
        assert(decoded.cw_bitmap == original.cw_bitmap);
        assert(!decoded.isFailed(0));
        assert(decoded.isFailed(1));
        assert(!decoded.isFailed(2));
        assert(decoded.isFailed(3));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_nack_frame() {
    TEST("NACK control frame") {
        uint32_t bitmap = 0b00000101;  // CWs 0 and 2 failed
        auto nack = ControlFrame::makeNack("W1AW", "VA2MVR", 100, bitmap);

        auto serialized = nack.serialize();
        assert(serialized.size() == 20);  // Still fits in 1 codeword

        auto parsed = ControlFrame::deserialize(serialized);
        assert(parsed.has_value());
        assert(parsed->type == FrameType::NACK);

        // Decode NACK payload
        auto np = NackPayload::decode(parsed->payload);
        assert(np.frame_seq == 100);
        assert(np.cw_bitmap == bitmap);
        assert(np.isFailed(0));
        assert(!np.isFailed(1));
        assert(np.isFailed(2));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_fixed_frame_helpers() {
    TEST("fixed frame helper policy") {
        assert(getFixedFramePayloadCapacity(CodeRate::R1_4) == 61);
        assert(getFixedFramePayloadCapacity(CodeRate::R1_2) == 141);
        assert(getFixedFramePayloadCapacity(CodeRate::R2_3) == 197);
        assert(getFixedFramePayloadCapacity(CodeRate::R3_4) == 221);

        Bytes oversized(300, 0xA5);
        auto frame = makeFixedDataFrame("VA2MVR", "W1AW", 42, oversized, CodeRate::R1_2);
        assert(frame.total_cw == kDefaultFixedFrameCodewords);
        assert(frame.payload.size() == getFixedFramePayloadCapacity(CodeRate::R1_2));
        assert(frame.payload_len == getFixedFramePayloadCapacity(CodeRate::R1_2));

        auto serialized = frame.serialize();
        auto parsed = DataFrame::deserialize(serialized);
        assert(parsed.has_value());
        assert(parsed->total_cw == kDefaultFixedFrameCodewords);
        assert(parsed->payload.size() == getFixedFramePayloadCapacity(CodeRate::R1_2));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_fixed_frame_reassemble_preserves_marker_boundary_byte() {
    TEST("fixed frame reassembly preserves 0xD5 at CW boundary") {
        constexpr CodeRate rate = CodeRate::R2_3;
        const size_t capacity = getFixedFramePayloadCapacity(rate);
        const size_t bytes_per_cw = getBytesPerCodeword(rate);
        const size_t payload_boundary_offset = bytes_per_cw - DataFrame::HEADER_SIZE;

        Bytes payload(capacity, 0x41);
        payload[payload_boundary_offset] = DATA_CW_MARKER;
        payload[payload_boundary_offset + 1] = 0x99;

        auto frame = makeFixedDataFrame("VA2MVR", "W1AW", 77, payload, rate);
        auto serialized = frame.serialize();

        assert(serialized.size() == kDefaultFixedFrameCodewords * bytes_per_cw);
        assert(serialized[bytes_per_cw] == DATA_CW_MARKER);
        assert(serialized[bytes_per_cw + 1] == 0x99);

        auto encoded = encodeFixedFrame(serialized, rate, kDefaultFixedFrameCodewords);
        auto soft_bits = bytesToSoftBits(encoded);
        assert(soft_bits.size() == kDefaultFixedFrameCodewords * LDPC_CODEWORD_BITS);

        auto status = decodeFixedFrame(soft_bits, rate, kDefaultFixedFrameCodewords);
        assert(status.fixed_frame);
        assert(status.allSuccess());

        auto reassembled = status.reassemble();
        assert(reassembled == serialized);
        assert(reassembled[bytes_per_cw] == DATA_CW_MARKER);
        assert(reassembled[bytes_per_cw + 1] == 0x99);

        auto parsed = DataFrame::deserialize(reassembled);
        assert(parsed.has_value());
        assert(parsed->payload == payload);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_fixed_frame_variable_cw_roundtrip_per_rate() {
    TEST("fixed frame 4/6/8 CW roundtrip per rate") {
        const CodeRate rates[] = {
            CodeRate::R1_4,
            CodeRate::R1_2,
            CodeRate::R2_3,
            CodeRate::R3_4,
        };
        const int cw_counts[] = {4, 6, 8};

        for (CodeRate rate : rates) {
            const size_t bytes_per_cw = getBytesPerCodeword(rate);
            for (int cw_count : cw_counts) {
                const size_t capacity = getFixedFramePayloadCapacity(rate, cw_count);
                Bytes payload(capacity);
                for (size_t i = 0; i < payload.size(); ++i) {
                    payload[i] = static_cast<uint8_t>((i * 37 + cw_count) & 0xFF);
                }

                auto frame = makeFixedDataFrame("VA2MVR", "W1AW",
                                                static_cast<uint16_t>(100 + cw_count),
                                                payload, rate, cw_count);
                assert(frame.total_cw == cw_count);
                assert(frame.payload_len == capacity);

                auto serialized = frame.serialize();
                assert(serialized[12] == cw_count);
                assert(serialized.size() == static_cast<size_t>(cw_count) * bytes_per_cw);

                auto header = parseHeader(serialized);
                assert(header.valid);
                assert(header.total_cw == cw_count);

                auto encoded = encodeFixedFrame(serialized, rate, cw_count);
                assert(encoded.size() == static_cast<size_t>(cw_count) * LDPC_CODEWORD_BYTES);

                auto soft_bits = bytesToSoftBits(encoded);
                assert(soft_bits.size() == static_cast<size_t>(cw_count) * LDPC_CODEWORD_BITS);

                auto status = decodeFixedFrame(soft_bits, rate, cw_count);
                assert(status.fixed_frame);
                assert(status.decoded.size() == static_cast<size_t>(cw_count));
                assert(status.allSuccess());

                auto reassembled = status.reassemble();
                assert(reassembled == serialized);

                auto parsed = DataFrame::deserialize(reassembled);
                assert(parsed.has_value());
                assert(parsed->total_cw == cw_count);
                assert(parsed->payload == payload);
            }
        }

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_ofdm_burst_pad_header_classification() {
    TEST("ULPAD header classification") {
        constexpr CodeRate rate = CodeRate::R1_2;
        constexpr int cw_count = 4;
        const size_t payload_capacity =
            getFixedFramePayloadCapacity(rate, cw_count);

        auto pad = makeFixedDataFrame("K2DEF", kOFDMBurstPadCallsign,
                                      kOFDMBurstPadSeq, Bytes(payload_capacity, 0x5A),
                                      rate, cw_count);
        pad.flags |= Flags::PHYSICAL_BURST_END;
        const auto pad_header = parseHeader(pad.serialize());
        assert(pad_header.valid);
        assert(isOFDMBurstPadHeader(pad_header));

        // The reserved-looking sequence alone is not padding.
        auto normal_reserved_seq = makeFixedDataFrame(
            "K2DEF", "W1ABC", kOFDMBurstPadSeq, Bytes(payload_capacity, 0x33),
            rate, cw_count);
        assert(!isOFDMBurstPadHeader(parseHeader(normal_reserved_seq.serialize())));
        assert(!isOFDMBurstPadHeader(HeaderInfo{}));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_fixed_frame_encoder_cache_wire_identity() {
    TEST("fixed frame encoder cache preserves rate wire identity") {
        struct EncoderCase {
            CodeRate rate;
            uint8_t salt;
        };
        const std::array<EncoderCase, 6> cases{{
            {CodeRate::R1_4, 0x11},
            {CodeRate::R1_2, 0x33},
            {CodeRate::R2_3, 0x55},
            {CodeRate::R3_4, 0x77},
            {CodeRate::R5_6, 0x99},
            {CodeRate::R2_3, 0xBB},
        }};

        // Alternate rates, including a return to a previously-used cache
        // slot.  Compare against an independent fresh encoder so a matching
        // decoder-cache error cannot hide a bad key.
        for (const auto& tc : cases) {
            const size_t info_bytes = getBytesPerCodeword(tc.rate);
            Bytes info(info_bytes);
            for (size_t i = 0; i < info.size(); ++i) {
                info[i] = static_cast<uint8_t>((i * 37u + tc.salt) & 0xFFu);
            }

            const Bytes cached = encodeFixedFrame(info, tc.rate, /*cw_count=*/1);
            ultra::LDPCEncoder fresh(tc.rate);
            const Bytes expected = fresh.encode(info);
            assert(cached == expected);
        }

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

// BUG-R13-FRAME-SIZE-VS-CODEC: ONE rate table sizes every frame, and it is the codec's. For
// every CodeRate value - the five with a code and the two without (R1/3, R7/8) - the frame
// layer's information bytes per codeword equal what the LDPC codec actually returns, so no
// frame is ever sized for a codeword the codec does not produce.
void test_frame_sizing_matches_ldpc_codec() {
    TEST("frame info sizing == LDPC codec k for every code rate") {
        const CodeRate all[] = {CodeRate::R1_4, CodeRate::R1_3, CodeRate::R1_2, CodeRate::R2_3,
                                CodeRate::R3_4, CodeRate::R5_6, CodeRate::R7_8};
        for (CodeRate rate : all) {
            assert(getInfoBitsForRate(rate) == ultra::fec::LDPCCodec(rate).getInfoBits());
            ultra::LDPCDecoder decoder(rate);
            const std::vector<float> clean(LDPC_CODEWORD_BITS, 10.0f);  // all-zero codeword
            const auto info = decoder.decodeSoft(clean);
            assert(decoder.lastDecodeSuccess());
            // decodeSoft packs the codec's k information bits MSB-first into ceil(k / 8) bytes.
            assert(info.size() == (getInfoBitsForRate(rate) + 7) / 8);
        }
        // Exactly the five 802.11n base-matrix rates have a code.
        assert(isImplementedCodeRate(CodeRate::R1_4) && isImplementedCodeRate(CodeRate::R1_2) &&
               isImplementedCodeRate(CodeRate::R2_3) && isImplementedCodeRate(CodeRate::R3_4) &&
               isImplementedCodeRate(CodeRate::R5_6));
        assert(!isImplementedCodeRate(CodeRate::R1_3) && !isImplementedCodeRate(CodeRate::R7_8) &&
               !isImplementedCodeRate(CodeRate::AUTO));
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_codeword_status() {
    TEST("codeword status tracking") {
        CodewordStatus status;
        status.decoded = {true, false, true, false, true};

        assert(!status.allSuccess());

        // All success case
        CodewordStatus success;
        success.decoded = {true, true, true};
        assert(success.allSuccess());

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_frame_type_helpers() {
    TEST("frame type helpers") {
        assert(isControlFrame(FrameType::PROBE));
        assert(isControlFrame(FrameType::ACK));
        assert(isControlFrame(FrameType::NACK));
        assert(isControlFrame(FrameType::BEACON));
        assert(!isControlFrame(FrameType::DATA));

        assert(isDataFrame(FrameType::DATA));
        assert(isDataFrame(FrameType::DATA_START));
        assert(isDataFrame(FrameType::DATA_END));
        assert(!isDataFrame(FrameType::PROBE));

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_large_text_message() {
    TEST("large text message (multiple codewords)") {
        // Create a message that requires multiple codewords
        std::string message;
        for (int i = 0; i < 10; i++) {
            message += "This is line " + std::to_string(i) + " of the message. ";
        }

        auto data = DataFrame::makeData("VA2MVR", "W1AW", 999, message);

        std::cout << "\n  Message size: " << message.size() << " bytes\n";
        std::cout << "  Total codewords: " << (int)data.total_cw << "\n";

        auto serialized = data.serialize();
        std::cout << "  Serialized size: " << serialized.size() << " bytes\n";

        // Split into codewords
        auto codewords = splitIntoCodewords(serialized);
        std::cout << "  Codeword count: " << codewords.size() << "\n";
        assert(codewords.size() == data.total_cw);

        // Reassemble and parse
        auto reassembled = reassembleCodewords(codewords, serialized.size());
        auto parsed = DataFrame::deserialize(reassembled);

        assert(parsed.has_value());
        assert(parsed->payloadAsText() == message);
        std::cout << "  ";

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

// ============================================================================
// LDPC Integration Tests
// ============================================================================

void test_ldpc_control_frame_roundtrip() {
    TEST("LDPC encode/decode control frame (1 codeword)") {
        // Create and serialize a TURN_REQUEST frame
        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        auto serialized = ctrl.serialize();
        assert(serialized.size() == 20);

        // LDPC encode
        auto encoded = encodeFrameWithLDPC(serialized);
        assert(encoded.size() == 1);  // 1 codeword
        assert(encoded[0].size() == LDPC_CODEWORD_BYTES);  // 81 bytes

        std::cout << "\n  Frame: 20 bytes → LDPC: " << encoded[0].size() << " bytes\n";

        // Convert to soft bits (perfect LLRs)
        std::vector<std::vector<float>> soft_bits(1);
        for (uint8_t byte : encoded[0]) {
            for (int b = 7; b >= 0; --b) {
                int bit = (byte >> b) & 1;
                soft_bits[0].push_back(bit ? -5.0f : 5.0f);
            }
        }
        assert(soft_bits[0].size() == LDPC_CODEWORD_BITS);

        // LDPC decode
        auto status = decodeEachCodeword(soft_bits);
        assert(status.allSuccess());
        assert(status.decoded.size() == 1);
        assert(status.data[0].size() == 20);

        // Verify data matches
        assert(status.data[0] == serialized);

        // Parse and verify
        auto parsed = ControlFrame::deserialize(status.data[0]);
        assert(parsed.has_value());
        assert(parsed->type == FrameType::TURN_REQUEST);
        assert(parsed->src_hash == ctrl.src_hash);
        std::cout << "  ";

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_ldpc_data_frame_roundtrip() {
    TEST("LDPC encode/decode data frame (multiple codewords)") {
        std::string message = "Hello, this is a test message for LDPC multi-codeword!";
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 42, message);
        auto serialized = data.serialize();

        std::cout << "\n  Message: " << message.size() << " bytes\n";
        std::cout << "  Frame: " << serialized.size() << " bytes\n";
        std::cout << "  Expected codewords: " << (int)data.total_cw << "\n";

        // LDPC encode
        auto encoded = encodeFrameWithLDPC(serialized);
        assert(encoded.size() == data.total_cw);
        std::cout << "  Encoded: " << encoded.size() << " codewords × "
                  << encoded[0].size() << " bytes\n";

        // Convert all to soft bits
        std::vector<std::vector<float>> soft_bits(encoded.size());
        for (size_t cw = 0; cw < encoded.size(); cw++) {
            for (uint8_t byte : encoded[cw]) {
                for (int b = 7; b >= 0; --b) {
                    int bit = (byte >> b) & 1;
                    soft_bits[cw].push_back(bit ? -5.0f : 5.0f);
                }
            }
        }

        // LDPC decode
        auto status = decodeEachCodeword(soft_bits);
        assert(status.allSuccess());

        // Parse header from first codeword
        auto header = parseHeader(status.data[0]);
        assert(header.valid);
        assert(!header.is_control);
        assert(header.total_cw == data.total_cw);
        assert(header.payload_len == message.size());
        std::cout << "  Header valid, total_cw=" << (int)header.total_cw
                  << ", payload_len=" << header.payload_len << "\n";

        // Reassemble
        auto reassembled = status.reassemble();
        assert(reassembled.size() == serialized.size());
        assert(reassembled == serialized);

        // Parse and verify message
        auto parsed = DataFrame::deserialize(reassembled);
        assert(parsed.has_value());
        assert(parsed->payloadAsText() == message);
        std::cout << "  ";

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_ldpc_simulated_codeword_loss() {
    TEST("LDPC with simulated codeword loss (per-CW recovery)") {
        std::string message = "This message will have codeword 2 corrupted!";
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 100, message);
        auto serialized = data.serialize();

        // LDPC encode
        auto encoded = encodeFrameWithLDPC(serialized);
        assert(encoded.size() >= 3);  // Need at least 3 codewords for this test

        std::cout << "\n  Codewords: " << encoded.size() << "\n";

        // Convert to soft bits, but corrupt codeword 2
        std::vector<std::vector<float>> soft_bits(encoded.size());
        for (size_t cw = 0; cw < encoded.size(); cw++) {
            for (uint8_t byte : encoded[cw]) {
                for (int b = 7; b >= 0; --b) {
                    int bit = (byte >> b) & 1;
                    float llr = bit ? -5.0f : 5.0f;

                    // Corrupt codeword 2 by flipping LLR signs (simulate bit errors)
                    if (cw == 2) {
                        llr = -llr;  // All bits wrong = LDPC will fail
                    }

                    soft_bits[cw].push_back(llr);
                }
            }
        }

        // LDPC decode - codeword 2 should fail
        auto status = decodeEachCodeword(soft_bits);

        assert(!status.allSuccess());
        assert(status.decoded[0] == true);   // CW0 (header) OK
        assert(status.decoded[1] == true);   // CW1 OK
        assert(status.decoded[2] == false);  // CW2 FAILED (corrupted)
        if (encoded.size() > 3) {
            assert(status.decoded[3] == true);  // CW3 OK
        }

        // Header should still be parseable
        auto header = parseHeader(status.data[0]);
        assert(header.valid);
        assert(header.total_cw == data.total_cw);
        std::cout << "  Header still valid despite CW2 loss\n  ";

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_header_parsing() {
    TEST("header parsing from first codeword") {
        // Test control frame
        auto ctrl = ControlFrame::makeTurnRequest("VA2MVR", "W1AW");
        auto ctrl_data = ctrl.serialize();
        auto ctrl_header = parseHeader(ctrl_data);

        assert(ctrl_header.valid);
        assert(ctrl_header.is_control);
        assert(ctrl_header.type == FrameType::TURN_REQUEST);
        assert(ctrl_header.total_cw == 1);
        assert(ctrl_header.src_hash == hashCallsign("VA2MVR"));
        assert(ctrl_header.dst_hash == hashCallsign("W1AW"));

        // Test data frame
        auto data = DataFrame::makeData("W1AW", "VA2MVR", 1234, "Test payload data");
        auto data_serialized = data.serialize();
        auto chunks = splitIntoCodewords(data_serialized);
        auto data_header = parseHeader(chunks[0]);

        assert(data_header.valid);
        assert(!data_header.is_control);
        assert(data_header.type == FrameType::DATA);
        assert(data_header.total_cw == data.total_cw);
        assert(data_header.payload_len == 17);  // "Test payload data"
        assert(data_header.seq == 1234);

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_codeword_identification() {
    TEST("codeword identification (marker + index)") {
        // Create a data frame that will have multiple codewords
        std::string message = "Test message for codeword identification";
        auto data = DataFrame::makeData("VA2MVR", "W1AW", 100, message);
        auto serialized = data.serialize();
        auto codewords = splitIntoCodewords(serialized);

        assert(codewords.size() >= 3);  // Should have at least 3 CWs

        // CW0 opens with the header magic (0x554C)
        assert(codewords[0][0] == ((MAGIC_V2 >> 8) & 0xFF));
        assert(codewords[0][1] == (MAGIC_V2 & 0xFF));

        // CW1+ open with marker 0xD5 and their index
        assert(codewords[1][0] == DATA_CW_MARKER);
        assert(codewords[1][1] == 1);
        assert(codewords[2][0] == DATA_CW_MARKER);
        assert(codewords[2][1] == 2);

        // Verify reassembly still works
        auto reassembled = reassembleCodewords(codewords, serialized.size());
        assert(reassembled == serialized);

        auto parsed = DataFrame::deserialize(reassembled);
        assert(parsed.has_value());
        assert(parsed->payloadAsText() == message);

        std::cout << "  CW0: HEADER (0x554C magic)\n";
        std::cout << "  CW1: DATA index=1 (0xD5 marker)\n";
        std::cout << "  CW2: DATA index=2 (0xD5 marker)\n  ";

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_wire_data_mode_validation() {
    TEST("a data mode outside the protocol's modes is a malformed frame") {
        auto require = [](bool ok, const char* what) {
            if (!ok) throw std::runtime_error(what);
        };
        const Modulation undefined_mod = static_cast<Modulation>(9);  // the gap below QAM256

        // MODE_CHANGE: payload[0] modulation, payload[1] rate.
        auto mc = [](Modulation m, CodeRate r) {
            return ControlFrame::deserialize(
                ControlFrame::makeModeChange("VA2MVR", "W1AW", 3, m, r, 12.0f, 0.2f, 0).serialize());
        };
        require(mc(Modulation::QAM16, CodeRate::R2_3).has_value(), "valid MODE_CHANGE refused");
        require(mc(Modulation::MFSK16_FAST, CodeRate::R1_4).has_value(), "MC-DPSK MODE_CHANGE refused");
        require(!mc(Modulation::QPSK, CodeRate::R1_3).has_value(), "MODE_CHANGE with R1/3 accepted");
        require(!mc(Modulation::QPSK, CodeRate::R7_8).has_value(), "MODE_CHANGE with R7/8 accepted");
        require(!mc(Modulation::QPSK, CodeRate::AUTO).has_value(), "MODE_CHANGE with AUTO rate accepted");
        require(!mc(undefined_mod, CodeRate::R1_2).has_value(), "MODE_CHANGE with modulation 9 accepted");
        require(!mc(Modulation::AUTO, CodeRate::R1_2).has_value(), "MODE_CHANGE with AUTO modulation accepted");

        // Burst descriptor: payload[2] modulation, payload[3] rate.
        auto bh = [](Modulation m, CodeRate r) {
            return ControlFrame::deserialize(
                ControlFrame::makeBurstHeader("VA2MVR", "W1AW", 1, 8, 4, m, r, 0).serialize());
        };
        require(bh(Modulation::QAM64, CodeRate::R3_4).has_value(), "valid descriptor refused");
        require(!bh(Modulation::QPSK, CodeRate::R1_3).has_value(), "descriptor with R1/3 accepted");
        require(!bh(undefined_mod, CodeRate::R1_2).has_value(), "descriptor with modulation 9 accepted");
        // payload[1] codewords per frame: the sanitized range only (BUG-DESCRIPTOR-CW-UNBOUNDED).
        auto bhcw = [](uint8_t cw) {
            return ControlFrame::deserialize(ControlFrame::makeBurstHeader(
                "VA2MVR", "W1AW", 1, 8, cw, Modulation::QPSK, CodeRate::R1_2, 0).serialize());
        };
        require(bhcw(1).has_value() && bhcw(16).has_value(), "descriptor with 1 or 16 codewords refused");
        require(!bhcw(0).has_value(), "descriptor with 0 codewords accepted");
        require(!bhcw(17).has_value() && !bhcw(255).has_value(), "descriptor with 17 / 255 codewords accepted");

        // FILE_CANCEL names its transfer in payload[0] (BUG-FILE-CANCEL-NAMES-NO-TRANSFER); 0 = unnamed.
        {
            const auto fc = ControlFrame::deserialize(
                ControlFrame::makeFileCancel("VA2MVR", "W1AW", 0xA7).serialize());
            require(fc.has_value() && fc->fileCancelTransferId() == 0xA7, "FILE_CANCEL transfer id lost");
            const auto old_peer = ControlFrame::deserialize(
                ControlFrame::makeFileCancel("VA2MVR", "W1AW").serialize());
            require(old_peer.has_value() && old_peer->fileCancelTransferId() == 0,
                    "an unnamed FILE_CANCEL must read as transfer 0");
        }

        // Other control frames carry no mode: their payload bytes are not judged as one.
        // The SACK (selective_repeat_arq.cpp): a NACK-built frame retyped to ACK, payload
        // 01 09 00 03 FF FF (rate byte 9 is no CodeRate).
        auto ack = ControlFrame::makeNack("VA2MVR", "W1AW", /*seq=*/0x0109, 0x0003FFFFu);
        ack.type = FrameType::ACK;
        require(ControlFrame::deserialize(ack.serialize()).has_value(), "SACK refused");

        // CONNECT: AUTO or a protocol mode; CONNECT_ACK: the committed profile.
        auto con = [](uint8_t m, uint8_t r) {
            return ConnectFrame::deserialize(
                ConnectFrame::makeConnect("VA2MVR", "W1AW", 0x07, 0xFF, m, r).serialize());
        };
        require(con(0xFF, 0xFF).has_value(), "AUTO CONNECT refused");
        require(con(static_cast<uint8_t>(Modulation::QPSK),
                    static_cast<uint8_t>(CodeRate::R1_2)).has_value(), "forced CONNECT refused");
        require(!con(0xFF, static_cast<uint8_t>(CodeRate::R1_3)).has_value(),
                "CONNECT forcing R1/3 accepted");
        require(!con(9, 0xFF).has_value(), "CONNECT forcing modulation 9 accepted");
        auto ack_frame = [](CodeRate r) {
            return ConnectFrame::deserialize(
                ConnectFrame::makeConnectAck("W1AW", "VA2MVR", 0x01, Modulation::QPSK, r,
                                             10.0f, 0.1f, 4).serialize());
        };
        require(ack_frame(CodeRate::R1_2).has_value(), "valid CONNECT_ACK refused");
        require(!ack_frame(CodeRate::R1_3).has_value(), "CONNECT_ACK committing R1/3 accepted");

        // The enum's every implemented value is a wire mode (keeps the predicate in step with
        // the enum and isImplementedCodeRate).
        for (int r = 0; r <= 6; ++r) {
            const auto rate = static_cast<CodeRate>(r);
            require(isWireDataMode(Modulation::QPSK, rate) == isImplementedCodeRate(rate),
                    "isWireDataMode disagrees with isImplementedCodeRate");
        }
        for (int m = 0; m <= 12; ++m) {
            const auto mod = static_cast<Modulation>(m);
            require(isWireModulation(mod) == (m != 9), "isWireModulation disagrees with the enum");
        }

        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

void test_callsign_hash_never_reserved() {
    TEST("no callsign hashes to a reserved address (0 = no session, 0xFFFFFF = broadcast)") {
        auto require = [](bool ok, const std::string& what) {
            if (!ok) throw std::runtime_error(what);
        };
        // Plain DJB2 maps these real-format callsigns to 0 or to 0xFFFFFF.
        for (const char* call : {"KM0FBW", "KZ6ADG", "AD4GTG", "FP6ASW", "GG3KGZ", "GT3NAJ",
                                 "TW5OVJ", "VR4DIX", "XH6BYX", "FP6AVM", "GG3KHJ", "GT3NNZ"}) {
            const uint32_t h = hashCallsign(call);
            require(isAssignableCallsignHash(h) && h <= 0xFFFFFF,
                    std::string(call) + " hashes to a reserved address");
            require(hashCallsign(call) == h, "hash must be deterministic");
        }
        // Every other callsign keeps its hash (the extra round runs only on a reserved value).
        require(hashCallsign("VA2MVR") == ((static_cast<uint32_t>([] {
                    uint32_t x = 5381;
                    for (char c : std::string("VA2MVR")) x = ((x << 5) + x) ^ static_cast<uint8_t>(c);
                    return x;
                }())) & 0xFFFFFF),
                "an ordinary callsign's hash is unchanged");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

// Station identification (INV-STATION-ID-001): a callsign in a control frame's 6 payload bytes.
static void requireTrue(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}
static void requireTrue(bool ok, const std::string& what) { requireTrue(ok, what.c_str()); }

void test_station_id_frames() {
    TEST("station ID: callsign packing, IDENT / DISCONNECT / close ACK, the SACK at 0xFFFF") {
        const auto ident = ControlFrame::makeIdent("VA2XYZ", "W1AW");
        requireTrue(isControlFrame(FrameType::IDENT), "IDENT is a control frame");
        const auto ident_wire = ControlFrame::deserialize(ident.serialize());
        requireTrue(ident_wire && ident_wire->type == FrameType::IDENT, "IDENT survives the wire");
        requireTrue(stationIdOf(*ident_wire) == std::optional<std::string>("VA2XYZ"), "IDENT names its sender");

        const auto disc = ControlFrame::deserialize(ControlFrame::makeDisconnect("VA2XYZ", "W1AW").serialize());
        requireTrue(disc && (disc->flags & Flags::STATION_ID) && stationIdOf(*disc) == std::optional<std::string>("VA2XYZ"),
                    "the DISCONNECT identifies its sender");
        requireTrue(disc->seq == DISCONNECT_SEQ && !isDisconnectAck(*disc), "the DISCONNECT is not its own ACK");

        const auto close_ack = ControlFrame::deserialize(ControlFrame::makeCloseAck("W1AW", "VA2XYZ").serialize());
        requireTrue(close_ack && isDisconnectAck(*close_ack) && stationIdOf(*close_ack) == std::optional<std::string>("W1AW"),
                    "the close's ACK is one and identifies its sender");

        // A SACK at base 0xFFFF (SelectiveRepeatARQ::sendSack: a NACK frame typed ACK) is never the
        // close's ACK and identifies nobody.
        auto sack = ControlFrame::makeNack("W1AW", "VA2XYZ", DISCONNECT_SEQ, 0);
        sack.type = FrameType::ACK;
        requireTrue(!isDisconnectAck(sack) && !stationIdOf(sack), "a SACK at 0xFFFF: no close ACK, no ID");
        requireTrue(!stationIdOf(ControlFrame::makeAck("W1AW", "VA2XYZ", 42)), "a data ACK identifies nobody");

        // The ID must name the frame's source: a payload whose callsign does not hash to SRC_HASH is refused.
        auto forged = ControlFrame::makeIdent("VA2XYZ", "W1AW");
        const auto other = ControlFrame::makeIdent("K9ZZZ", "W1AW");
        forged.seq = other.seq;
        std::memcpy(forged.payload, other.payload, ControlFrame::PAYLOAD_SIZE);
        requireTrue(!stationIdOf(forged), "an ID that does not match the source hash is refused");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

// INV-CALLSIGN-CODEC-001: every path carries a callsign exactly - base up to 11 of A-Z 0-9 '/', SSID
// -0..-15 its own field - or refuses it; nothing is cut (8P/VE2ABC left as 8P/VE2AB until 2026-12-10).
void test_callsign_codec() {
    TEST("callsign codec: parse rules, call64 / call48 bounds, every frame at 8-11 characters, SSID recovery") {
        // Parse: what is refused, and the exact text of what is accepted.
        for (const char* bad : {"", "AB", "/VE3ABC", "VE3ABC/", "VE3//ABC", "K1-A", "W1AW-16", "W1AW-07",
                                "W1AW-", "W1AW-1-2", "VE3/W1ABC/PX", "W1_AW", "--------"}) {
            const auto r = parseCallsign(bad);
            requireTrue(!r.call && !r.reason.empty(), std::string("refused with a reason: ") + bad);
            requireTrue(!isValidCallsign(bad), std::string("not valid: ") + bad);
        }
        requireTrue(parseCallsign(" va2mvr/p ").call->text() == "VA2MVR/P", "case and blanks only");
        requireTrue(parseCallsign("W1AW-0").call->ssid == 0 && parseCallsign("W1AW").call->ssid == -1,
                    "-0 is not none");
        requireTrue(sanitizeCallsign("VP2V/VE2ABC-15") == "VP2V/VE2ABC-15", "sanitize never cuts");

        // Bounds: the largest call64 fits 64 bits (in fact 62); call48 and its marker fit 48 bits and
        // never read 0xFFFF in bytes 0-1 (the SACK echo at DISCONNECT_SEQ).
        {
            uint8_t b[8];
            requireTrue(packCallsign64("//////////", b) == false, "invalid never packs");
            requireTrue(packCallsign64("9/99999/999-15", b), "the largest digits pack");
            requireTrue(b[0] < 0x40, "call64 < 2^62");
            requireTrue(unpackCallsign64(b) == std::optional<std::string>("9/99999/999-15"), "and unpack");
            const uint8_t all_ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
            requireTrue(!unpackCallsign64(all_ff), "beyond 38^11 x 17: no callsign");
            uint8_t c[6];
            requireTrue(packCallsignBase48("999999999", c), "a 9-character base packs to call48");
            requireTrue(!(c[0] == 0xFF && c[1] == 0xFF), "call48 bytes 0-1 never 0xFFFF");
            requireTrue(!packCallsignBase48("VA2MVR/QRP", c), "a 10-character base does not");
            packLongCallsignMarker48(c);
            requireTrue(isLongCallsignMarker48(c) && !(c[0] == 0xFF && c[1] == 0xFF) &&
                            !unpackCallsignBase48(c), "the marker: no base, never 0xFFFF");
            // A character after the end digit is no callsign: "AB" + end + "C" in call64.
            uint64_t v = 0;
            for (uint64_t d : {1, 2, 0, 3, 0, 0, 0, 0, 0, 0, 0}) v = v * 38 + d;
            v *= 17;
            uint8_t gap[8];
            for (int k = 7; k >= 0; --k) { gap[k] = static_cast<uint8_t>(v & 0xFF); v >>= 8; }
            requireTrue(!unpackCallsign64(gap), "a character after the end: not a packed callsign");
        }

        // Every frame that carries callsign text, at 8, 9, 10 and 11 characters, with and without SSID.
        const char* calls[] = {"W1ABC/MM", "W1ABC/MM-0", "8P/VE2ABC", "8P/VE2ABC-7", "VA2MVR/QRP",
                               "VA2MVR/QRP-0", "VP2V/VE2ABC", "VP2V/VE2ABC-15", "W1AW", "W1AW-0"};
        for (const char* call : calls) {
            const std::string want(call);
            const auto parsed = *parseCallsign(call).call;
            const bool long_base = parsed.base.size() > kMaxCallsign48BaseChars;
            for (const auto& made : {ConnectFrame::makeConnect(want, "W1AW", ModeCapabilities::ALL, 0xFF),
                                     ConnectFrame::makeConnectAck(want, "W1AW", static_cast<uint8_t>(WaveformMode::OFDM_CHIRP), Modulation::QPSK,
                                                                  CodeRate::R1_2, 10.0f, 0.2f, 4),
                                     ConnectFrame::makeConnectNak(want, "W1AW")}) {
                const auto wire = made.serialize();
                requireTrue(wire.size() == 34, "the CONNECT frames are 34 bytes");
                const auto back = ConnectFrame::deserialize(wire);
                requireTrue(back && back->getSrcCallsign() == want && back->src_hash == hashCallsign(want),
                            "a CONNECT frame carries " + want + " exactly");
            }
            const auto ident = ControlFrame::deserialize(ControlFrame::makeIdent(want, "W1AW").serialize());
            requireTrue(ident && stationIdOf(*ident) == std::optional<std::string>(want),
                        "IDENT carries " + want + " exactly");
            const auto disc = ControlFrame::deserialize(ControlFrame::makeDisconnect(want, "W1AW").serialize());
            const auto ack = ControlFrame::deserialize(ControlFrame::makeCloseAck(want, "W1AW").serialize());
            requireTrue(disc && ack && (disc->flags & Flags::STATION_ID) && isDisconnectAck(*ack),
                        "DISCONNECT / close ACK of " + want + " stay recognisable");
            if (long_base) {
                requireTrue(isLongCallsignMarker48(disc->payload) && !stationIdOf(*disc) && !stationIdOf(*ack),
                            want + ": a 10-11 character base marks the close (the IDENT lead names it)");
                requireTrue(callsignNeedsTeardownIdentLead(want), want + " needs the teardown IDENT lead");
            } else {
                // The SSID is recovered from the source hash: -0 and none stay apart.
                requireTrue(stationIdOf(*disc) == std::optional<std::string>(want) &&
                                stationIdOf(*ack) == std::optional<std::string>(want),
                            "DISCONNECT / close ACK name " + want + " (SSID from the hash)");
                requireTrue(!callsignNeedsTeardownIdentLead(want), want + " needs no lead");
            }
        }
        // A callsign the codec cannot carry is never cut into one it can: the frame names nobody.
        const auto too_long = ConnectFrame::deserialize(
            ConnectFrame::makeConnect("VP2V/VE2ABCD", "W1AW", ModeCapabilities::ALL, 0xFF).serialize());
        requireTrue(too_long && too_long->getSrcCallsign().empty(), "a 12-character base is not cut to 11");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

// INV-HANDSHAKE-TONE-ACK-001: the CONNECT_ACK word round-trips every responder pick, rejects codes no
// responder sends, and a burst in one call's CRC domain verifies in no other (nor as a data ACK).
void test_connect_ack_tone_word() {
    TEST("tone CONNECT_ACK word: round trip, invalid codes, CRC domain separation") {
        namespace tba = ultra::waveform::tone_burst_ack;
        struct Pick { WaveformMode wf; Modulation mod; CodeRate rate; int cw; LadderRungId rung; };
        const Pick picks[] = {
            {WaveformMode::MC_DPSK, Modulation::MFSK16, CodeRate::R1_4, 1, LadderRungId::ROBUST_LOW},
            {WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_2, 2, LadderRungId::ROBUST},
            {WaveformMode::OFDM_CHIRP, Modulation::QAM32, CodeRate::R2_3, 16, LadderRungId::OFDM_CHIRP},
            {WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R7_8, 4, LadderRungId::OFDM_CHIRP},
            {WaveformMode::OFDM_NARROW, Modulation::QPSK, CodeRate::R1_2, 8, LadderRungId::OFDM_NARROW},
        };
        for (const auto& p : picks) {
            for (const bool forced : {false, true}) {
                ConnectAckTone a;
                a.waveform = p.wf; a.modulation = p.mod; a.code_rate = p.rate; a.cw_count = p.cw;
                a.rung = p.rung; a.forced_profile = forced; a.phy_mask_v1 = !forced;
                a.snr_db = 13.0f; a.fading_index = 0.6f; a.tx_release_ms = 510;
                const uint32_t w = packConnectAckWord(a);
                const auto back = unpackConnectAckWord(connectAckWordOf(connectAckTonePayload(w)));
                requireTrue(back.has_value(), "a responder pick unpacks");
                requireTrue(back->waveform == a.waveform && back->modulation == a.modulation &&
                                back->code_rate == a.code_rate && back->cw_count == a.cw_count &&
                                back->rung == a.rung && back->forced_profile == forced &&
                                back->phy_mask_v1 == !forced,
                            "every protocol field survives");
                requireTrue(std::fabs(back->snr_db - 14.0f) < 0.01f, "SNR to the nearest 2 dB step");
                requireTrue(std::fabs(back->fading_index - 0.6f) < 0.01f, "fading to 0.2");
                requireTrue(back->tx_release_ms >= 510 && back->tx_release_ms < 550,
                            "the release rounds UP (never answer inside the peer's VOX hang)");
            }
        }
        requireTrue(!unpackConnectAckWord(3u), "waveform code 3: no responder sends it");
        requireTrue(!unpackConnectAckWord((9u << 2)), "modulation 9: unused");
        requireTrue(!unpackConnectAckWord((7u << 6)), "code rate 7: unused");
        requireTrue(!unpackConnectAckWord((7u << 13)), "rung 7: unused");
        // A profile whose fields disagree with its waveform: no responder sends it as a tone (its own
        // `fits` check uses this unpack), so the initiator refuses it - the collision's false word
        // read OFDM_NARROW DBPSK (BUG-TONE-CONNECT-ACK-COLLISION-FALSE-ACCEPT).
        {
            const auto word = [](WaveformMode wf, Modulation mod, LadderRungId rung) {
                ConnectAckTone a;
                a.waveform = wf; a.modulation = mod; a.code_rate = CodeRate::R1_4; a.cw_count = 1;
                a.rung = rung;
                return unpackConnectAckWord(packConnectAckWord(a));
            };
            requireTrue(!word(WaveformMode::OFDM_NARROW, Modulation::DBPSK, LadderRungId::OFDM_NARROW),
                        "OFDM with a differential constellation: refused");
            requireTrue(!word(WaveformMode::OFDM_CHIRP, Modulation::MFSK16, LadderRungId::OFDM_CHIRP),
                        "OFDM with 16-FSK: refused");
            requireTrue(!word(WaveformMode::OFDM_CHIRP, Modulation::QAM256, LadderRungId::OFDM_CHIRP),
                        "OFDM with a constellation the band does not carry: refused");
            requireTrue(!word(WaveformMode::MC_DPSK, Modulation::QAM16, LadderRungId::ROBUST),
                        "MC-DPSK with a coherent constellation: refused");
            requireTrue(!word(WaveformMode::OFDM_CHIRP, Modulation::QPSK, LadderRungId::OFDM_NARROW),
                        "a wideband answer on the 500 Hz rung: refused");
            requireTrue(!word(WaveformMode::OFDM_NARROW, Modulation::QPSK, LadderRungId::UNKNOWN),
                        "an OFDM answer with no rung: refused");
            requireTrue(!word(WaveformMode::MC_DPSK, Modulation::DQPSK, LadderRungId::OFDM_CHIRP),
                        "MC-DPSK on an OFDM rung: refused");
            requireTrue(word(WaveformMode::MC_DPSK, Modulation::DBPSK, LadderRungId::UNKNOWN).has_value(),
                        "MC-DPSK with no rung named: an answer a responder sends");
            // Every MC-DPSK ladder rung and every OFDM entry rung a responder commits passes.
            for (const auto id : {LadderRungId::ROBUST_LOW, LadderRungId::ROBUST_MID, LadderRungId::ROBUST,
                                  LadderRungId::STANDARD}) {
                const auto r = connection_policy::ladderRungForId(id);
                requireTrue(word(r.waveform, r.modulation, id).has_value(), "an MC-DPSK ladder rung unpacks");
            }
            for (const auto wf : {WaveformMode::OFDM_CHIRP, WaveformMode::OFDM_NARROW}) {
                const LadderRungId id =
                    wf == WaveformMode::OFDM_CHIRP ? LadderRungId::OFDM_CHIRP : LadderRungId::OFDM_NARROW;
                for (const auto m : {Modulation::BPSK, Modulation::QPSK, Modulation::QAM8, Modulation::QAM16,
                                     Modulation::QAM32, Modulation::QAM64}) {
                    requireTrue(word(wf, connection_policy::committedModulationFor(wf, m), id).has_value(),
                                "an OFDM commit unpacks");
                }
            }
            // The word's check bits beyond the CRC-12: the fraction of the 2^16 profile codes (waveform,
            // modulation, rate, codewords, rung) a chance word lands in.
            uint32_t ok = 0;
            for (uint32_t w = 0; w < (1u << 16); ++w) ok += unpackConnectAckWord(w).has_value() ? 1u : 0u;
            const double frac = static_cast<double>(ok) / 65536.0;
            std::printf("    [info] %u of 65536 profile codes unpack (%.4f, %.1f check bits)\n", ok, frac,
                        -std::log2(frac));
            requireTrue(frac < 0.1, "a chance word mostly names no profile a responder sends");
        }

        const uint32_t a_hash = hashCallsign("W1ABC");
        const uint32_t b_hash = hashCallsign("K2DEF");
        const uint16_t dom = connectAckCrcDomain(a_hash, b_hash);
        requireTrue(dom != tba::kDataAckCrcDomain, "a call's domain is never the data ACKs'");
        requireTrue(dom != connectAckCrcDomain(b_hash, a_hash), "the domain is ordered (who called whom)");
        ConnectAckTone a;
        a.waveform = WaveformMode::OFDM_CHIRP; a.modulation = Modulation::QAM16;
        a.code_rate = CodeRate::R2_3; a.cw_count = 8; a.rung = LadderRungId::OFDM_CHIRP;
        const auto payload = connectAckTonePayload(packConnectAckWord(a));
        const auto dibits = tba::encodePayloadDibits(payload, tba::rungCmdCrcSpanEnabled(), dom);
        tba::PayloadDecodeStats stats;
        requireTrue(tba::decodePayloadDibits(dibits, stats, tba::rungCmdCrcSpanEnabled(), dom).has_value(),
                    "it verifies in its call's domain");
        requireTrue(!tba::decodePayloadDibits(dibits, stats).has_value(), "never as a data ACK");
        requireTrue(!tba::decodePayloadDibits(dibits, stats, tba::rungCmdCrcSpanEnabled(),
                                              connectAckCrcDomain(a_hash, hashCallsign("G4XYZ")))
                         .has_value(),
                    "nor in another call's domain");
        const auto data_ack = tba::encodePayloadDibits(payload);
        requireTrue(!tba::decodePayloadDibits(data_ack, stats, tba::rungCmdCrcSpanEnabled(), dom).has_value(),
                    "a data ACK never verifies as a CONNECT_ACK");
        PASS();
    } catch (const std::exception& e) {
        FAIL(e.what());
    }
}

int main() {
    std::cout << "=== ULTRA Protocol v2 Frame Tests ===\n\n";

    test_callsign_hashing();
    test_callsign_hash_never_reserved();
    test_callsign_validation();
    test_channel_report_and_quantizers();
    test_control_frame_size();
    test_control_frame_roundtrip();
    test_burst_header_roundtrip();
    test_wire_data_mode_validation();
    test_control_frame_crc();
    test_control_frame_magic();
    test_phy_mask_header_roundtrip_patterns();
    test_phy_mask_header_crc_tampering();
    test_phy_mask_header_inverted_crc_tampering();
    test_phy_mask_header_unknown_version_scheme();
    test_phy_mask_header_reserved_rejection();
    test_phy_mask_header_mask_count_mismatch();
    test_phy_mask_header_out_of_range_bits();
    test_phy_mask_capability_roundtrip();
    test_connect_frame_roundtrip_and_crc();
    test_ladder_rung_wire_roundtrip();
    test_data_frame_codeword_count();
    test_data_frame_roundtrip();
    test_data_frame_crc();
    test_split_into_codewords();
    test_reassemble_codewords();
    test_malformed_headers_and_status_edges();
    test_nack_payload();
    test_nack_frame();
    test_fixed_frame_helpers();
    test_fixed_frame_reassemble_preserves_marker_boundary_byte();
    test_fixed_frame_variable_cw_roundtrip_per_rate();
    test_ofdm_burst_pad_header_classification();
    test_fixed_frame_encoder_cache_wire_identity();
    test_frame_sizing_matches_ldpc_codec();
    test_codeword_status();
    test_frame_type_helpers();
    test_station_id_frames();
    test_callsign_codec();
    test_connect_ack_tone_word();
    test_large_text_message();

    // LDPC integration tests
    std::cout << "\n=== LDPC Integration Tests ===\n\n";
    test_ldpc_control_frame_roundtrip();
    test_ldpc_data_frame_roundtrip();
    test_ldpc_simulated_codeword_loss();
    test_header_parsing();
    test_codeword_identification();

    std::cout << "\n=== Results ===\n";
    std::cout << "Passed: " << tests_passed << "\n";
    std::cout << "Failed: " << tests_failed << "\n";

    return tests_failed > 0 ? 1 : 0;
}
