#include <algorithm>
#include <array>
#include <cstddef>
#include <ios>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "check.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/write_timeline.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKey;
using engine::TraceKind;

struct Replay {
    std::array<CallTrace, 3> tx{};
    std::array<CallTrace, 2> rx{};
    AuditEvidence evidence;

    Replay() {
        tx[0].kind = TraceKind::KeyedSpan;
        tx[0].key = TraceKey::Data;
        tx[1].kind = TraceKind::DataKeyDown;
        tx[1].epoch = 2;
        tx[1].turn = 7;
        tx[1].rung = RungCode{3};
        tx[1].chirp = sync::ChirpLength::Short;
        tx[2].kind = TraceKind::Member;
        tx[2].seq = 65538;
        tx[2].slot = 1;
        tx[2].offset = 9;
        tx[2].length = 12;
        rx[0].kind = TraceKind::KeyedSpan;
        rx[0].key = TraceKey::Ack;
        rx[1].kind = TraceKind::AckSent;
        rx[1].word_set = true;
        rx[1].word.group = 3;
        rx[1].word.frame_mask = 4;
        rx[1].word.rung = RungCode{4};
        rx[1].word.move_epoch = 2;
        evidence.data.members.push_back({1, 2, 5, 9, false});
        evidence.outcomes.members.push_back({{5, 9}, false, engine::TraceRead::Decoded, 0});
        evidence.acks.claims.push_back({1, 9, true});
        sim::StationAirSpans a;
        sim::StationAirSpans b;
        a.keyed = {{0, 9}};
        b.deaf = {{5, 7}};
        b.keyed = {{9, 11}};
        b.clipped = {{11, 12}};
        evidence.air.rows = airTimeline(a, b, 12, {});
        for (auto& row : evidence.air.rows) {
            if (row.span.begin == 0)
                row.charge = {AirUse::DataHead, AirSide::Sender, 0};
            else if (row.span.begin < 9)
                row.charge = {AirUse::Useful, AirSide::Sender, 0, 0};
            else if (row.span.begin == 9)
                row.charge = {AirUse::Ack, AirSide::Receiver, 0};
            else
                row.charge = {AirUse::Close};
        }
    }

    AuditCall call() const { return {{tx}, {rx}, rawStream(100), 1.0}; }

    std::string csv(std::size_t sender) const {
        std::ostringstream out;
        CHECK(writeTimeline(out, call(), evidence, sender));
        return out.str();
    }
};

}  // namespace

ULTRA_TEST(timelineUsesPhysicalStationNamesAndHalfOpenStreamOffsets) {
    const Replay example;
    const auto text = example.csv(1);
    CHECK(
        text.starts_with("start,end,station,category,kind,rung,detail\n"
                         "0,5,B,data_head,DATA,3,turn=7 epoch=2 chirp=short\n"));
    CHECK(text.find("5,7,B,useful,DATA,3,turn=7 epoch=2 chirp=short slot=1 seq=65538 bytes=9..21 "
                    "accepted=1 deaf=A\n") != std::string::npos);
    CHECK(text.find("9,11,A,ack,ACK,,epoch=2 group=3 mask=4 command=4 valid=1\n") !=
          std::string::npos);
    CHECK(text.ends_with("11,12,,close,,,- clipped=A\n"));
    const auto reversed = example.csv(0);
    CHECK(reversed.find("5,7,A,useful,DATA,3,") != std::string::npos);
    CHECK(reversed.find("accepted=1 deaf=B\n") != std::string::npos);
    std::istringstream rows(text);
    std::string line;
    std::size_t count = 0;
    while (std::getline(rows, line)) {
        CHECK(std::ranges::count(line, ',') == 6);
        ++count;
    }
    CHECK(count == example.evidence.air.rows.size() + 1);
}

ULTRA_TEST(shortTimelineMarksOnlyTheIntersectedCallsignBytes) {
    Replay example;
    auto call = example.call();
    call.stream.setup = DataSetup::Short;
    std::ostringstream partial;
    CHECK(writeTimeline(partial, call, example.evidence, 0));
    CHECK(partial.str().find("bytes=9..21 accepted=1 callsign=9..18") != std::string::npos);
    example.tx[2].offset = 18;
    std::ostringstream body;
    CHECK(writeTimeline(body, call, example.evidence, 0));
    CHECK(body.str().find("callsign=") == std::string::npos);
}

ULTRA_TEST(timelineDoesNotInventAnAckClaimOrPromoteAnUnacceptedMember) {
    Replay example;
    example.evidence.outcomes.members[0].accepted.reset();
    example.evidence.acks.claims.front().valid = false;
    CHECK(example.csv(0).find("accepted=0 deaf=B") != std::string::npos);
    CHECK(example.csv(1).find("command=4 valid=0") != std::string::npos);
    example.rx[1].word_set = false;
    CHECK(example.csv(1).find("claim=missing valid=0") != std::string::npos);
    example.rx[1].word_set = true;
    example.rx[1].word.type = wire::AckType::Close;
    CHECK(example.csv(1).find("ack,ACK,,close\n") != std::string::npos);
    example.evidence.acks.claims.clear();
    CHECK(example.csv(1).find("claim=unverified") != std::string::npos);
}

ULTRA_TEST(timelineUsesTheCheckedRowsAndReportsOutputFailure) {
    const Replay example;
    std::ostringstream out;
    out.setstate(std::ios::badbit);
    CHECK(!writeTimeline(out, example.call(), example.evidence, 1));
    bool caught = false;
    try {
        (void)example.csv(2);
    } catch (const std::invalid_argument&) {
        caught = true;
    }
    CHECK(caught);
}

}  // namespace ultra::sweep
