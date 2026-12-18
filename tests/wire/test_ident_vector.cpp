// A monitor has neither station's call key. The wire's public key and the frame are sufficient.

#include <array>
#include <cstdint>
#include <variant>

#include "check.hpp"
#include "wire/control_frame.hpp"
#include "wire/ident_vector.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

ULTRA_TEST(aMonitorReadsBothCallsignsFromThePublicIdent) {
    const auto key = publicKey();
    const auto caller = makeCallsign("VE2ABC");
    const auto callee = makeCallsign("W1AW");
    CHECK(caller && callee);
    if (!caller || !callee) return;
    const ControlFrame sent{43760, hashCallsign(*caller), hashCallsign(*callee),
                            Ident{*caller, callee}};
    std::array<std::uint8_t, kLongContentBytes> plain{};
    std::array<std::uint8_t, kLongBlockBytes> sealed{};
    packControl(sent, plain);
    sealInfoBlock(plain, controlKey(sent, callsignKey(*callee)), sealed);
    CHECK(sealed == ident_vector::kToW1aw);
    for (const auto& block : {ident_vector::kToW1aw, ident_vector::kToK1abc}) {
        CHECK(infoBlockAccepts(block, &key));
        const auto frame = openControl(block);
        CHECK(frame && frame->seq == sent.seq && frame->from == sent.from);
        if (!frame) continue;
        const auto* ident = std::get_if<Ident>(&frame->body);
        const auto peer = block == ident_vector::kToW1aw ? callee : makeCallsign("K1ABC");
        CHECK(ident && ident->station == *caller && ident->peer == peer);
        CHECK(peer && frame->to == hashCallsign(*peer));
    }
}

}  // namespace ultra::wire
