#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/stations.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tools/sent_data_fixture.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::sweep {

using test::burstOf;
using test::kLow;
using test::limits;
using test::payload;
using test::robustFrameSamples;

// Members follow the chirp the record names (Codex on 6e66863f): five whole members behind either
// length, OFDM (after the anchor and the descriptor) and robust (after the head), at the frames'
// own lengths, and a cut one sample before the last member's end leaves exactly four.
ULTRA_TEST(membersFollowTheChirpLengthTheRecordNames) {
    constexpr std::uint16_t kMembers = 5;
    const auto descriptor = tx::ofdmDescriptorShape(phy::kWideOfdm);
    for (const auto chirp : {sync::ChirpLength::Full, sync::ChirpLength::Short}) {
        for (const RungCode rung : {kLow, kRobustRungCodes.front()}) {
            const auto data = rx::ofdmDataShape(phy::kWideOfdm, rung);
            const auto frame = static_cast<SampleTime>(data ? phy::frameSamples(data->shape)
                                                            : robustFrameSamples(rung));
            const auto records = burstOf(rung, chirp, kMembers);
            const auto head = static_cast<SampleTime>(
                data ? sync::anchorSamples(sync::ofdmChirp(phy::kWideOfdm, chirp)) +
                           phy::frameSamples(descriptor.shape)
                     : sync::anchorSamples(sync::chirpOf(Band::Wide, chirp)));
            const SampleTime first = records[1].chirp_at + head;
            const SampleTime last_end = first + static_cast<SampleTime>(kMembers) * frame;
            AuditCall call{{records},
                           {},
                           {kMembers * payload(rung), link::kFileHeaderBytes},
                           airSeconds(last_end, 0.0)};
            const auto sent = sentData(call, true, limits());
            CHECK(sent.members.size() == kMembers && !sent.over_capacity);
            if (sent.members.size() != kMembers) return;
            for (std::size_t i = 0; i < kMembers; ++i)
                CHECK(sent.members[i].begin == first + static_cast<SampleTime>(i) * frame &&
                      sent.members[i].end == first + static_cast<SampleTime>(i + 1) * frame);
            call.elapsed_s = airSeconds(last_end - 1, 0.0);
            const auto cut = sentData(call, true, limits());
            CHECK(cut.members.size() == kMembers - 1 &&
                  cut.capacity_bytes == (kMembers - 1) * payload(rung));
        }
    }
}

}  // namespace ultra::sweep
