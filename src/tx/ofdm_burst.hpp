#pragma once

// An OFDM burst as it goes on the air (docs/design/link.md, The OFDM burst; docs/design/tx.md):
// the anchor (the geometry's dual chirp), the descriptor (M5 S3; none in a slice 1 burst), then
// the members back to back, at the places sync::ofdmBurstPlaces gives (rx reads them there).

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "fec/codec.hpp"
#include "phy/ofdm.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_air.hpp"
#include "wire/control_frame.hpp"

namespace ultra::tx {

// Where a rendered burst's frames lie: sync's places, shifted by the band filter's precursor, and
// the rendered key-down's length (its tail counted once). link keys the ACK from `total`.
struct OfdmBurstLayout {
    sync::OfdmBurstPlaces places;
    std::size_t lead;   // the anchor's first sample in the rendered burst: the filter's precursor
    std::size_t total;  // the rendered key-down: lead + places.end() + the filter's tail
};

// The descriptor's frame (wire::Descriptor, a short control frame sealed with the pair key): its
// 160 information bits (16 content bytes and the CRC) in 648 air bits, QPSK at the geometry's
// pilot spacing. Its shape is phy::ofdmShape's at rung 4, the QPSK rung, so reading it never
// depends on the rung it announces (tx.md, The OFDM burst). The engine gives rx
// this shape in its expectation: rx never imports tx.
struct OfdmDescriptorShape {
    phy::OfdmShape shape;
    fec::CodeSpec code;
};
inline constexpr std::size_t kDescriptorAirBits = 648;
// Its code, the same on every geometry: only its cells' layout depends on the band.
inline constexpr fec::CodeSpec kDescriptorCode{.info_bits = wire::kShortBlockBytes * 8,
                                               .air_bits = kDescriptorAirBits};
inline constexpr RungCode kDescriptorRung = kOfdmRungCodes.front();  // the slowest OFDM rung
OfdmDescriptorShape ofdmDescriptorShape(const phy::OfdmGeometry& geometry);

// A burst of `members` frames of `member`'s shape at its geometry's held band (ofdmBand at
// ofdmBandTransitionHz), with the descriptor when `descriptor` is true, after the anchor when
// `anchored` (sync::ofdmBurstPlaces) or with the descriptor first (sync::ofdmChirplessPlaces, S7:
// a burst without the anchor always has a descriptor): the filter's precursor and tail are its
// taps' halves.
OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members, bool descriptor,
                                bool anchored, sync::ChirpLength anchor = sync::ChirpLength::Full);
inline OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members,
                                       bool descriptor) {
    return ofdmBurstLayout(member, members, descriptor, true);
}
// Where each frame of the burst ends in its samples, the last at the burst's whole length: the
// head (which carries member 0 when there is no descriptor), then every member after it.
std::vector<std::size_t> ofdmFrameEnds(const OfdmBurstLayout& layout, std::size_t members,
                                       bool descriptor);
// A slice 1 burst's: no descriptor.
inline OfdmBurstLayout ofdmBurstLayout(const phy::OfdmShape& member, std::size_t members) {
    return ofdmBurstLayout(member, members, false);
}

struct OfdmBurst {
    std::vector<float> samples;
    OfdmBurstLayout layout;
};

// A burst's frames, each packed as fec::Codec::encode writes them: the descriptor's air bits
// (kDescriptorAirBits; empty for a burst without one) and one entry per member.
struct OfdmBurstAirs {
    std::span<const std::uint8_t> descriptor;
    std::span<const std::vector<std::uint8_t>> members;
    // False: no anchor, the descriptor (which must be there, and say full_anchor false) first
    // (link.md, The anchor).
    bool anchored = true;
    // An anchored burst's chirp (sync::ofdmChirp at it): Short only where the receiver named it.
    sync::ChirpLength anchor = sync::ChirpLength::Full;
};

// The burst at `peak` (its analytic envelope's largest value, within kLimitTolerance): the anchor
// in `order`, the descriptor if there is one (at kDescriptorRung's held clip and limit), then one
// member per entry of `airs.members` (each tables.shape's air bits) at the rung's (ofdmClip), all
// at the geometry's held band. The first frame (the descriptor, or member 0) renders with the
// chirp (ofdmKeyDown), the rest alone (ofdmFrameOnAir), and assembleMembers joins them with every
// chirp and LTS a reference. `rung` names the members' clip; it must be an OFDM rung of
// tables.shape's geometry.
// A join whose limiter ran out of runs (LimitOutcome::reached false) stays over the level: the
// burst goes as it is where every core certifies at `peak` (certifyBurst), as the stream sends it
// (tx.md, Streaming is on); where one would not, the stream stops, and holdPeak's one common gain
// stands for that stop here, the only place it is used.
OfdmBurst ofdmBurst(const phy::OfdmTables& tables, RungCode rung, const OfdmBurstAirs& airs,
                    sync::ChirpOrder order, double peak);
// A slice 1 burst: no descriptor.
inline OfdmBurst ofdmBurst(const phy::OfdmTables& tables, RungCode rung,
                           std::span<const std::vector<std::uint8_t>> members,
                           sync::ChirpOrder order, double peak) {
    return ofdmBurst(tables, rung, OfdmBurstAirs{.descriptor = {}, .members = members}, order,
                     peak);
}

// ofdmBurst's three steps, for a caller that keeps rendered frames (OfdmRenderCache). Each frame
// renders alone, so its audio is a function of its arguments only.
// The burst's first frame: the anchor in `order` with the descriptor (at kDescriptorRung's held
// clip and limit), or with member 0 when `airs` has no descriptor; the descriptor alone when `airs`
// is not anchored.
struct OfdmFrameOnAir;
OfdmFrameOnAir ofdmBurstHead(const phy::OfdmTables& tables, RungCode rung,
                             const OfdmBurstAirs& airs, sync::ChirpOrder order, double peak);
// A member after the head, alone, at `rung`'s held clip and limit.
OfdmFrameOnAir ofdmBurstMember(const phy::OfdmTables& tables, RungCode rung,
                               std::span<const std::uint8_t> air, double peak);
// The frames of `airs` joined (the head first, then the members after it) and held at `peak`:
// one per member, plus the descriptor when there is one; the head carries the anchor if
// airs.anchored.
OfdmBurst assembleBurst(const phy::OfdmShape& member, std::span<const OfdmFrameOnAir> frames,
                        const OfdmBurstAirs& airs, double peak);

// The held band's taps of `geometry` (phy::kWideOfdm or phy::kNarrowOfdm): every OFDM burst's.
const std::vector<float>& ofdmBurstTaps(const phy::OfdmGeometry& geometry);

// A frame's settings at `rung`'s held clip and limit (ofdmClip) on the geometry, its PEP held at
// limitLevel(geometry, peak): every frame the station sends. Throws std::invalid_argument for a
// rung that is not OFDM on the geometry.
OfdmAirSettings ofdmAirSettings(const phy::OfdmGeometry& geometry, RungCode rung, double peak);

// The common gain a key-down takes when its envelope (envelopePeak) is over `peak`: every sample
// scaled by peak / that envelope, so references and data keep their ratio, nothing moves and the
// length holds; audio at or under `peak` is left as it is. Returns the gain applied (1 if none).
double holdPeak(std::vector<float>& audio, double peak);

// The batch form of the stream's send-or-stop for joined members on `geometry` at `peak` (the
// PEP): a join the pass left over its level goes as it is where every core certifies at the PEP,
// as the stream sends it; where one would not, the stream stops, and holdPeak's one gain to the
// level stands for that stop. Every batch render of joined members ends here.
void holdUncertified(OfdmMembers& joined, const phy::OfdmGeometry& geometry, double peak);

}  // namespace ultra::tx
