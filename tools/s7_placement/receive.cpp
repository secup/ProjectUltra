#include <algorithm>
#include <memory>
#include <span>
#include <stdexcept>

#include "rx/robust_receiver.hpp"
#include "s7_placement/placement.hpp"
#include "sync_cost/cpu.hpp"
#include "tx/ofdm_burst.hpp"
#include "wire/info_block.hpp"

namespace ultra::placement {
namespace {

rx::ChirplessPlan planFor(RungCode rung, rx::ReplyWindow window) {
    const auto spec = tx::ofdmDescriptorShape(kGeometry);
    const auto accept = [key = dataKey()](std::span<const std::uint8_t> block,
                                          const fec::CodeSpec&) {
        return wire::infoBlockAccepts(block, &key);
    };
    const rx::OfdmBurstExpectation expected{.geometry = &kGeometry,
                                            .descriptor_shape = spec.shape,
                                            .descriptor_code = spec.code,
                                            .settled_rung = rung,
                                            .window = kMembers,
                                            .from = {1},
                                            .to = {2},
                                            .order = sync::ChirpOrder::DownUp,
                                            .accepts = accept,
                                            .reply_window = window};
    const auto pool = std::make_shared<rx::PriorPool>(
        rx::PriorPath{expected.from, expected.to, kGeometry.carriers});
    const auto decoder = rx::prepareOfdmBurst(expected, sync::ofdmChirp(kGeometry), pool);
    const auto plan = rx::chirplessPlan(decoder);
    if (!plan) throw std::logic_error("invalid W2 expectation");
    return *plan;
}

struct Push {
    std::size_t end;
    std::size_t candidates;
    std::size_t reads;
};

// No competing chirps or cuts. Reads are an ordered prefix of the scan, including refusals
// without an event. Replay outside the receiver timer and verify that prefix at every push.
void trace(Pass& pass, const Recording& rec, const sync::LtsSearch& search, double hz,
           std::span<const Push> pushes) {
    const auto delay = static_cast<SampleTime>(rec.filter_delay);
    sync::LtsWindowScan scan(search, pass.window.from + delay, pass.window.to + delay);
    for (const auto& push : pushes) {
        scan.advance(std::span(rec.analytic).first(push.end), 0, hz, pass.candidates);
        if (push.candidates != pass.candidates.size() || push.reads > push.candidates)
            throw std::logic_error("inconsistent candidate trace");
    }
    if (pushes.empty() || pass.work.structure_reads != pushes.back().reads)
        throw std::logic_error("descriptor read after placement");
}

}  // namespace

Pass receive(const Cell& cell, const Recording& recording, SampleTime end_offset) {
    Pass pass{};
    const SampleTime to = recording.first + end_offset;
    pass.window = {to - kWidth + 1, to};
    const auto prior = sync::CfoPrior{kDialHz + cell.error_hz,
                                      sync::phantomBoundHz(sync::ofdmChirp(kGeometry)), false};
    const auto stream = std::span(recording.analytic);
    std::vector<Push> pushes;
    const auto start = synccost::cpuSeconds();
    const auto plan = planFor(cell.rung, pass.window);
    rx::ChirplessBurst reader(plan, prior, {}, recording.filter_delay);
    std::size_t end = 0;
    while (end < stream.size()) {
        end = std::min(end + static_cast<std::size_t>(rx::RobustReceiver::kStepSamples),
                       stream.size());
        const bool scanning = pass.events.empty();
        const rx::ChirpClaims claims{.through = static_cast<SampleTime>(end) -
                                                static_cast<SampleTime>(recording.filter_delay),
                                     .held = {}};
        const bool done =
            reader.advance(stream.first(end), 0, claims, end == stream.size(), pass.events);
        reader.drainWork(pass.work);
        if (scanning)
            pushes.push_back({end, pass.work.structure_candidates, pass.work.structure_reads});
        if (done) break;
        if (end == stream.size()) throw std::logic_error("incomplete receiver pass");
    }
    pass.cpu_s = synccost::cpuSeconds() - start;
    trace(pass, recording, *plan.search, prior.hz, pushes);
    return pass;
}

}  // namespace ultra::placement
