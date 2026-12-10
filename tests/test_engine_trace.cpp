// N2: the protocol-engine trace format (src/protocol/engine_trace.hpp) - record round trips, the
// writer thread's file, a cut trace refused, and the DATA-frame redaction (content gone, structure
// and CRC intact).

#include "protocol/engine_trace.hpp"
#include "protocol/file_transfer.hpp"
#include "protocol/frame_v2.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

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

    // FILE_START: flags, size and CRC kept, the filename masked.
    Bytes start{static_cast<uint8_t>(PayloadType::FILE_START), 0x01, 0x03, 0x00, 0x52, 0x08,
                0xCB, 0xF4, 0x39, 0x26};
    const std::string name = "private_notes.txt";
    start.insert(start.end(), name.begin(), name.end());
    const Bytes rs = redactDataFrame(dataFrame(start, 9));
    const auto ps = v2::DataFrame::deserialize(ByteSpan(rs.data(), rs.size()));
    CHECK(ps.has_value(), "FILE_START redacted frame parses");
    if (ps) {
        CHECK(std::equal(start.begin(), start.begin() + 10, ps->payload.begin()),
              "FILE_START metadata kept");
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

int main() {
    testBodyRoundTrip();
    testWriterFileAndParse();
    testRedaction();
    testKindClasses();
    if (g_failures == 0) std::printf("EngineTrace: all checks passed\n");
    return g_failures == 0 ? 0 : 1;
}
