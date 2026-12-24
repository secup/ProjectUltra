// Exercise preparation and output with synthetic observations only.
#include <sstream>
#include <stdexcept>
#include <string>

#include "batch_report.hpp"
#include "check.hpp"

namespace ultra::parity {

namespace {

Case smallFile() {
    Case c{};
    c.seed = 7;
    c.file = true;
    c.payload = {42};
    c.cell.first_rung = kNoRung;
    c.cell.paths[0].snr_db = 20;
    c.cell.timeout_s = 60;
    return c;
}

QueueResult partialCall() {
    QueueResult result{};
    result.call.verdict = {samplesFromMs(60'000), true, false};
    auto& v2 = result.call.v2.emplace();
    v2.setup = "short";
    v2.policy = "provisional";
    v2.costs = "slowest";
    v2.picked_rung = v2.first_sent_rung = RungCode{2};
    v2.bursts.at(2) = 2;
    v2.members.at(2) = 2;
    v2.stream_bytes = 75;
    result.times.resize(2);
    result.times[0].received = 1'000'000;
    result.times[0].confirmed = 1'200'000;
    result.times[1].received = 2'860'000;
    return result;
}

}  // namespace

ULTRA_TEST(statusOrderChangesOffsetsButNotTheItems) {
    const auto c = smallFile();
    const auto first = prepareQueue(c, QueueOrder::StatusFirst);
    const auto last = prepareQueue(c, QueueOrder::StatusLast);
    const auto single = prepareQueue(c, QueueOrder::Single);
    CHECK(first.size() == 2 && last.size() == 2 && single.size() == 1);
    CHECK(first.at(0).end == 28 && last.at(0).end == 29);
    CHECK(first.at(1).end == 57 && last.at(1).end == 57);
    CHECK(first.at(0).payload == last.at(1).payload && first.at(0).payload.size() == 20);
    CHECK(first.at(0).metadata.type == link::ContentType::Message);
    CHECK(first.at(1).metadata.name == "sample.bin" && last.at(0).metadata.name == "sample.bin");
    CHECK(first.at(1).payload == c.payload && last.at(0).payload == c.payload);
    CHECK(single.at(0).end == last.at(0).end && single.at(0).payload == c.payload);
}

ULTRA_TEST(aMixedQueueRequiresTheNamedItem) {
    auto c = smallFile();
    c.file = false;
    CHECK(prepareQueue(c, QueueOrder::Single).at(0).end == 9);
    bool rejected = false;
    try {
        (void)prepareQueue(c, QueueOrder::StatusLast);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    CHECK(rejected);
}

ULTRA_TEST(bothStationsReceiveThroughTheRadiosFilter) {
    auto c = smallFile();
    for (const auto& station : sweep::configsOf(c.cell, 2))
        CHECK(!station.receiver.if_filter);
    c.cell.radios.if_filter = sim::IfFilter::design({.low_hz = 100.0, .high_hz = 2900.0});
    CHECK(c.cell.radios.if_filter.has_value());
    for (const auto& station : sweep::configsOf(c.cell, 2)) {
        const auto& filter = station.receiver.if_filter;
        CHECK(filter && filter->config().high_hz == 2900.0);
    }
}

ULTRA_TEST(mixedEvidenceKeepsTheConfirmedPrefixAndTheUnconfirmedReceipt) {
    auto c = smallFile();
    c.if_filter = "100/2900";
    const auto items = prepareQueue(c, QueueOrder::StatusFirst);
    std::ostringstream out;
    writeBatch(out, c, items, partialCall(), {"file", "good"});
    const std::string details =
        "7,wide,good,20,0,100/2900,slowest,2880000,short,0,2,2,2,2,2880000,1,0,";
    const auto expected =
        details + "0,status,20,28,1000000,1200000\n" + details + "1,file,1,29,2860000,-1\n";
    CHECK(out.str().ends_with(expected));
}

ULTRA_TEST(mixedEvidenceChargesOnlyTheEncodedSizeOfEachItem) {
    auto c = smallFile();
    c.payload = receiverLog(4096, c.seed);
    const auto items = prepareQueue(c, QueueOrder::StatusLast);
    const auto size = items.at(0).end;
    CHECK(size < c.payload.size());
    CHECK(items.at(1).end == size + 28);
    auto result = partialCall();
    CHECK(result.call.v2.has_value());
    if (!result.call.v2) return;
    auto& v2 = *result.call.v2;
    v2.stream_bytes = items.at(1).end + 18;
    v2.members.at(2) = 1;
    v2.bursts.at(2) = 1;
    result.times.assign(2, ItemTimes{});
    std::ostringstream out;
    writeBatch(out, c, items, result, {"log", "poor"});
    CHECK(out.str().find(",0,log,4096," + std::to_string(size) + ",-1,-1\n") != std::string::npos);
    CHECK(out.str().ends_with(",1,status,20,28,-1,-1\n"));
}

ULTRA_TEST(aMissingStationRecordCannotWritePartialBatchEvidence) {
    const auto c = smallFile();
    const auto items = prepareQueue(c, QueueOrder::StatusLast);
    auto result = partialCall();
    result.call.v2.reset();
    std::ostringstream out;
    bool rejected = false;
    try {
        writeBatch(out, c, items, result, {"file", "good"});
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    CHECK(rejected && out.str().empty());
}

}  // namespace ultra::parity
