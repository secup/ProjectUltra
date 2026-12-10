// N2: the protocol-engine trace format (src/protocol/engine_trace.hpp) - record round trips, the
// writer thread's file, a cut trace refused, and the DATA-frame redaction (content gone, structure
// and CRC intact).

#include "protocol/engine_trace.hpp"
#include "protocol/engine_trace_codec.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>

using namespace ultra;
using namespace ultra::protocol;
using namespace ultra::protocol::trace;

static int g_failures = 0;
#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__);               \
            std::printf(__VA_ARGS__);                                      \
            std::printf("\n");                                             \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

static Bytes dataFrame(const Bytes& payload, uint16_t seq = 7) {
    return v2::DataFrame::makeData("W1ABC", "K2DEF", seq, payload).serialize();
}

static void testBodyRoundTrip() {
    BodyWriter w;
    w.u8(0xAB).u16(0xBEEF).u32(0xDEADBEEFu).u64(0x0123456789ABCDEFull).i32(-5).f32(-3.25f)
        .f64(1.0 / 3.0).boolean(true).bytes(Bytes{1, 2, 3}).str("K2DEF");
    const Bytes body = w.take();
    BodyReader r(body);
    CHECK(r.u8() == 0xAB, "u8");
    CHECK(r.u16() == 0xBEEF, "u16");
    CHECK(r.u32() == 0xDEADBEEFu, "u32");
    CHECK(r.u64() == 0x0123456789ABCDEFull, "u64");
    CHECK(r.i32() == -5, "i32");
    CHECK(r.f32() == -3.25f, "f32");
    CHECK(r.f64() == 1.0 / 3.0, "f64 must be bit exact");
    CHECK(r.boolean(), "bool");
    CHECK((r.bytes() == Bytes{1, 2, 3}), "bytes");
    CHECK(r.str() == "K2DEF", "str");
    CHECK(r.ok() && r.atEnd(), "reader should end exactly");
    (void)r.u8();
    CHECK(!r.ok(), "a read past the end clears ok()");
    const float nan_bits_in = std::nanf("");
    BodyWriter wn;
    wn.f32(nan_bits_in);
    const Bytes nb = wn.take();
    BodyReader rn(nb);
    CHECK(std::isnan(rn.f32()), "NaN survives");
}

static void testWriterFileAndParse() {
    const auto path = (std::filesystem::temp_directory_path() / "ultra_engine_trace_test.uetr").string();
    {
        TraceWriter w;
        CHECK(w.open(path), "open %s", path.c_str());
        for (uint64_t i = 0; i < 1000; ++i) {
            BodyWriter b;
            b.u64(i).f32(static_cast<float>(i) * 0.5f);
            w.append(i * 10, i % 2 ? Kind::FrameEvms : Kind::OutToneAck, b.data());
        }
        w.close();
    }
    std::vector<Record> recs;
    std::string err;
    CHECK(readTraceFile(path, recs, &err), "read: %s", err.c_str());
    CHECK(recs.size() == 1000, "records %zu", recs.size());
    bool in_order = true;
    for (size_t i = 0; i < recs.size(); ++i) {
        BodyReader r(recs[i].body);
        in_order = in_order && recs[i].t_ms == i * 10 && r.u64() == i &&
                   recs[i].kind == (i % 2 ? Kind::FrameEvms : Kind::OutToneAck);
    }
    CHECK(in_order, "records come back in order, whole");
    // serializeTrace / parseTrace agree with the writer.
    const Bytes again = serializeTrace(recs);
    std::vector<Record> recs2;
    CHECK(parseTrace(again, recs2, &err) && recs2.size() == recs.size(), "serialize round trip");
    // A cut trace is refused, not read short.
    Bytes cut = again;
    cut.resize(cut.size() - 3);
    CHECK(!parseTrace(cut, recs2, &err), "a cut record must be refused");
    Bytes bad = again;
    bad[0] = 'X';
    CHECK(!parseTrace(bad, recs2, &err), "a bad magic must be refused");
    std::filesystem::remove(path);
}

static void testRedaction() {
    // A text object: {0x04, id, text}. The text goes, the prefix stays, the frame still parses.
    Bytes text{static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 0x2A};
    const std::string secret = "my secret message, never in a trace";
    text.insert(text.end(), secret.begin(), secret.end());
    const Bytes frame = dataFrame(text);
    const Bytes red = redactDataFrame(frame);
    CHECK(red.size() == frame.size(), "length kept");
    const auto parsed = v2::DataFrame::deserialize(ByteSpan(red.data(), red.size()));
    CHECK(parsed.has_value(), "the redacted frame must pass its CRCs");
    if (parsed) {
        CHECK(parsed->seq == 7 && parsed->payload.size() == text.size(), "header and length kept");
        CHECK(parsed->payload[0] == text[0] && parsed->payload[1] == 0x2A, "object prefix kept");
        bool zero = true;
        for (size_t i = 2; i < parsed->payload.size(); ++i) zero = zero && parsed->payload[i] == 0;
        CHECK(zero, "object content zeroed");
    }
    const std::string as_text(red.begin(), red.end());
    CHECK(as_text.find("secret") == std::string::npos, "no content byte survives");

    // FILE_START: flags and size kept, the file's CRC32 zeroed, the filename masked.
    Bytes start{static_cast<uint8_t>(PayloadType::FILE_START), 0x01, 0x03, 0x00, 0x52, 0x08,
                0xCB, 0xF4, 0x39, 0x26};
    const std::string name = "private_notes.txt";
    start.insert(start.end(), name.begin(), name.end());
    const Bytes rs = redactDataFrame(dataFrame(start, 9));
    const auto ps = v2::DataFrame::deserialize(ByteSpan(rs.data(), rs.size()));
    CHECK(ps.has_value(), "FILE_START redacted frame parses");
    if (ps) {
        CHECK(std::equal(start.begin(), start.begin() + 6, ps->payload.begin()),
              "FILE_START type, flags and size kept");
        CHECK(ps->payload[6] == 0 && ps->payload[7] == 0 && ps->payload[8] == 0 &&
                  ps->payload[9] == 0,
              "FILE_START's content CRC32 zeroed");
        CHECK(std::string(ps->payload.begin() + 10, ps->payload.end()) ==
                  std::string(name.size(), 'f'),
              "filename masked, length kept");
    }

    // FILE_DATA: transfer id and offset kept, the chunk zeroed.
    Bytes chunk{static_cast<uint8_t>(PayloadType::FILE_DATA), 0x03, 0x00, 0x01, 0x00, 0x99, 0x98};
    const Bytes rc = redactDataFrame(dataFrame(chunk, 10));
    const auto pc = v2::DataFrame::deserialize(ByteSpan(rc.data(), rc.size()));
    CHECK(pc && std::equal(chunk.begin(), chunk.begin() + 5, pc->payload.begin()) &&
              pc->payload[5] == 0 && pc->payload[6] == 0,
          "FILE_DATA header kept, chunk zeroed");

    // A control frame passes unchanged; so does garbage.
    const Bytes ctrl = v2::ControlFrame::makeAck("W1ABC", "K2DEF", 3).serialize();
    CHECK(redactDataFrame(ctrl) == ctrl, "control frames are not touched");
    const Bytes junk{1, 2, 3};
    CHECK(redactDataFrame(junk) == junk, "a non-frame is returned as is");
}

static void testKindClasses() {
    CHECK(!isOutput(Kind::BurstGroup) && !isQuery(Kind::BurstGroup), "BurstGroup is an input");
    CHECK(isQuery(Kind::QueryRxActivity) && !isOutput(Kind::QueryRxActivity), "query class");
    CHECK(isOutput(Kind::OutToneAck) && !isContentOutput(Kind::OutToneAck), "output class");
    CHECK(isContentOutput(Kind::OutContentFile) && isOutput(Kind::OutContentFile), "content class");
    CHECK(std::string(kindName(Kind::OutToneAck)) == "OutToneAck", "names");
}

// The number of top-level members of an aggregate (brace-initializable by N convertibles).
namespace field_count {
struct Any {
    template <class T> operator T() const;
};
template <class T, class... A>
constexpr size_t count() {
    if constexpr (requires { T{A{}..., Any{}}; }) return count<T, A..., Any>();
    else return sizeof...(A);
}
}  // namespace field_count

// A field added to either config must be added to encodeConnectionConfig/decodeConnectionConfig
// (a replay would otherwise start from a default the live station did not run), then here.
static_assert(field_count::count<ConnectionConfig>() == 12,
              "ConnectionConfig changed: update the engine trace codec");
static_assert(field_count::count<ARQConfig>() == 5,
              "ARQConfig changed: update the engine trace codec");

static void testCodecRoundTrips() {
    ConnectionConfig c;
    c.arq.ack_timeout_ms = 1234;
    c.arq.max_retries = 3;
    c.arq.window_size = 16;
    c.arq.sack_delay_ms = 77;
    c.arq.ack_batch_size = 2;
    c.disconnect_timeout_ms = 999;
    c.connect_retries = 4;
    c.auto_accept = false;
    c.answer_calls = false;
    c.mode_capabilities = 0x05;
    c.preferred_mode = WaveformMode::OFDM_NARROW;
    c.forced_modulation = Modulation::QAM16;
    c.forced_code_rate = CodeRate::R2_3;
    c.fixed_frame_codewords = 8;
    c.mc_dpsk_num_carriers = 4;
    c.mc_dpsk_samples_per_symbol = 2048;
    BodyWriter w;
    encodeConnectionConfig(w, c);
    const Bytes b = w.take();
    BodyReader r(b);
    const ConnectionConfig d = decodeConnectionConfig(r);
    CHECK(r.ok() && r.atEnd(), "config body read exactly");
    CHECK(d.arq.ack_timeout_ms == 1234 && d.arq.max_retries == 3 && d.arq.window_size == 16 &&
              d.arq.sack_delay_ms == 77 && d.arq.ack_batch_size == 2 &&
              d.disconnect_timeout_ms == 999 && d.connect_retries == 4 && !d.auto_accept &&
              !d.answer_calls && d.mode_capabilities == 0x05 &&
              d.preferred_mode == WaveformMode::OFDM_NARROW &&
              d.forced_modulation == Modulation::QAM16 && d.forced_code_rate == CodeRate::R2_3 &&
              d.fixed_frame_codewords == 8 && d.mc_dpsk_num_carriers == 4 &&
              d.mc_dpsk_samples_per_symbol == 2048,
          "config round trip");

    waveform::tone_burst_ack::ToneBurstAckDetection det;
    det.payload.group_seq = 41;
    det.payload.frame_mask = 0xA5F0;
    det.payload.rate_hint = 5;
    det.payload.type = waveform::tone_burst_ack::AckType::Nack;
    det.payload.drive_advisory = 2;
    det.payload.move_epoch = 3;
    det.payload.rung_cmd = 1;
    det.detected_stream_offset = 123456789012ull;
    det.correlation_peak = 0.75f;
    det.noise_ratio = 11.5f;
    det.min_symbol_confidence = 2.25f;
    det.hamming_corrected_blocks = 2;
    det.symbol_ms_used = 40;
    det.frequency_offset_hz = -7.3f;
    det.frequency_prior_hz = -7.0f;
    BodyWriter wd;
    encodeToneDetection(wd, det);
    const Bytes bd = wd.take();
    BodyReader rd(bd);
    const auto dd = decodeToneDetection(rd);
    CHECK(rd.ok() && rd.atEnd(), "detection body read exactly");
    CHECK(dd.payload.group_seq == 41 && dd.payload.frame_mask == 0xA5F0 && dd.payload.rate_hint == 5 &&
              dd.payload.type == waveform::tone_burst_ack::AckType::Nack &&
              dd.payload.drive_advisory == 2 && dd.payload.move_epoch == 3 && dd.payload.rung_cmd == 1 &&
              dd.detected_stream_offset == 123456789012ull && dd.correlation_peak == 0.75f &&
              dd.noise_ratio == 11.5f && dd.min_symbol_confidence == 2.25f &&
              dd.hamming_corrected_blocks == 2 && dd.symbol_ms_used == 40 &&
              dd.frequency_offset_hz == -7.3f && dd.frequency_prior_hz == -7.0f,
          "tone detection round trip");

    std::vector<FrameCarrierReadings> frames(2);
    frames[0].frame_mod = Modulation::QPSK;
    frames[0].carriers = {{12.125, 0.5}, {-3.0, 1.0 / 3.0}};
    BodyWriter wc;
    encodeCarrierReadings(wc, frames);
    encodeFloats(wc, {1.5f, NAN, -2.0f});
    const Bytes bc = wc.take();
    BodyReader rc(bc);
    const auto fc = decodeCarrierReadings(rc);
    const auto fl = decodeFloats(rc);
    CHECK(rc.ok() && rc.atEnd(), "carrier body read exactly");
    CHECK(fc.size() == 2 && fc[0].frame_mod == Modulation::QPSK && fc[0].carriers.size() == 2 &&
              fc[0].carriers[1].weight == 1.0 / 3.0 && fc[0].carriers[0].reading_db == 12.125 &&
              !fc[1].measured(),
          "carrier readings round trip, doubles exact");
    CHECK(fl.size() == 3 && fl[0] == 1.5f && std::isnan(fl[1]) && fl[2] == -2.0f, "floats");

    BurstGroupObs g;
    g.group_seq = 300;
    Bytes text{static_cast<uint8_t>(PayloadType::TEXT_MESSAGE_OBJECT), 0x01, 'h', 'i'};
    g.frames = {dataFrame(text, 4), v2::ControlFrame::makeAck("W1ABC", "K2DEF", 3).serialize()};
    g.all_ok = true;
    g.quality = 0.5f;
    g.frame_mask = 0x0003;
    g.group_size = 2;
    g.geometry_proven = true;
    BodyWriter wg;
    g.encode(wg);
    const Bytes bg = wg.take();
    BodyReader rg(bg);
    const auto gg = BurstGroupObs::decode(rg);
    CHECK(rg.ok() && rg.atEnd(), "group body read exactly");
    CHECK(gg.group_seq == 300 && gg.frames.size() == 2 && gg.all_ok && gg.quality == 0.5f &&
              gg.frame_mask == 3 && gg.group_size == 2 && gg.geometry_proven,
          "group round trip");
    CHECK(gg.frames[0] == redactDataFrame(g.frames[0]) && gg.frames[0] != g.frames[0],
          "group DATA frames are redacted");
    CHECK(gg.frames[1] == g.frames[1], "group control frames are whole");
}

// The tap: the ticks between two records are one Tick record at the run's first tick, each
// elapsed_ms kept (LEB128); a record is stamped with the tick clock.
static void testTapTickRuns() {
    std::vector<Record> out;
    {
        EngineTap tap([&out](uint64_t t, Kind k, const Bytes& b) { out.push_back(Record{t, k, b}); });
        tap.tick(16);
        tap.tick(17);
        tap.tick(300);
        tap.record(Kind::Disconnect, {});
        tap.tick(100000);  // a multi-byte value
        tap.tick(0);
    }  // the destructor flushes the last run
    CHECK(out.size() == 3, "two tick runs around one record");
    if (out.size() != 3) return;
    std::vector<uint32_t> run;
    CHECK(out[0].kind == Kind::Tick && out[0].t_ms == 0 && decodeTickRun(out[0].body, run) &&
              run == std::vector<uint32_t>({16, 17, 300}),
          "the first run keeps each elapsed_ms, stamped at its start");
    CHECK(out[0].body.size() == 5, "a run of small ticks costs a byte or two per tick");
    CHECK(out[1].kind == Kind::Disconnect && out[1].t_ms == 333, "the record carries the tick clock");
    CHECK(out[2].t_ms == 333 && decodeTickRun(out[2].body, run) &&
              run == std::vector<uint32_t>({100000, 0}),
          "the second run round-trips a multi-byte value");
    Bytes cut = out[2].body;
    cut.pop_back();
    CHECK(!decodeTickRun(cut, run), "a cut run is refused");
}

int main() {
    testTapTickRuns();
    testBodyRoundTrip();
    testWriterFileAndParse();
    testRedaction();
    testKindClasses();
    testCodecRoundTrips();
    if (g_failures == 0) std::printf("EngineTrace: all checks passed\n");
    return g_failures == 0 ? 0 : 1;
}
