// INV-MCDPSK-DATA-COMBINE-001 - see mcdpsk_data_combiner.hpp.
#include "gui/modem/mcdpsk_data_combiner.hpp"

#include "fec/turbo_codec.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/mcdpsk_frame.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <optional>
#include <map>
#include <mutex>
#include <tuple>

namespace ultra {

namespace v2 = protocol::v2;
namespace mcf = protocol::mcdpsk_frame;

namespace {

constexpr float kReferenceLlr = 20.0f;  // a decoded codeword as LLRs (the demappers' clip)

using GeometryKey = std::tuple<int, int, int>;
GeometryKey keyOf(int codewords, CodeRate rate, Modulation modulation) {
    return {codewords, static_cast<int>(rate), static_cast<int>(modulation)};
}

size_t airBits(const McDpskDataCombiner::Geometry& g) {
    return static_cast<size_t>(mcf::airBitsFor(g.codewords, g.modulation));
}

// Packed MSB-first air bytes -> confident LLRs (positive = bit 0).
std::vector<float> llrsOf(const Bytes& air, size_t bits) {
    std::vector<float> out;
    out.reserve(bits);
    for (size_t i = 0; i < bits; ++i) {
        const uint8_t byte = air[i / 8];
        out.push_back(((byte >> (7 - (i % 8))) & 1u) ? -kReferenceLlr : kReferenceLlr);
    }
    return out;
}

// A v2 DATA frame for the geometry's codec (content irrelevant: the code is affine).
Bytes probeFrame(int codewords, CodeRate rate, uint8_t flags) {
    const size_t cap = mcf::payloadCapacity(codewords, rate);
    Bytes payload(std::min<size_t>(cap, 8), 0x5A);
    auto f = v2::DataFrame::makeData("PROBE", "PROBE", 1, payload, rate);
    f.flags = flags;
    return f.serialize();
}

uint8_t toggledTurnEnd(uint8_t flags) {
    return static_cast<uint8_t>(flags ^ v2::Flags::PHYSICAL_BURST_END);
}

// The v2 frame with its end-of-turn flag toggled.
Bytes withToggledTurnEnd(Bytes frame) {
    auto f = v2::DataFrame::deserialize(frame);
    if (!f) return frame;
    f->flags = toggledTurnEnd(f->flags);
    return f->serialize();
}

std::vector<float> flippedSoft(const std::vector<float>& soft, const std::vector<uint8_t>& flip) {
    std::vector<float> out(soft);
    for (size_t i = 0; i < out.size() && i < flip.size(); ++i) {
        if (flip[i]) out[i] = -out[i];
    }
    return out;
}

// One value per 16-FSK symbol: the XOR the flip pattern applies to the tone index (natural binary,
// the first air bit of a symbol is the tone index's MSB: demodulateMfskSoft / jointMfskSoftBits).
std::vector<uint8_t> toneMaskOf(const std::vector<uint8_t>& flip, int bps, size_t symbols) {
    std::vector<uint8_t> mask(symbols, 0);
    for (size_t s = 0; s < symbols; ++s) {
        uint8_t m = 0;
        for (int b = 0; b < bps; ++b) {
            const size_t i = s * static_cast<size_t>(bps) + static_cast<size_t>(b);
            if (i < flip.size() && flip[i]) m = static_cast<uint8_t>(m | (1u << (bps - 1 - b)));
        }
        mask[s] = m;
    }
    return mask;
}

bool hasObservation(const MultiCarrierDPSKDemodulator::MfskObservation& o) {
    return o.symbols > 0 && o.tones >= 2 && !o.E.empty();
}

// The observation cut to the frame's first `symbols` symbols (a first frame is demodulated over a
// window that may run past it).
MultiCarrierDPSKDemodulator::MfskObservation cutObservation(
    const MultiCarrierDPSKDemodulator::MfskObservation& o, size_t symbols) {
    MultiCarrierDPSKDemodulator::MfskObservation c;
    if (!hasObservation(o) || o.symbols < symbols) return c;
    const size_t m = static_cast<size_t>(o.tones);
    c.tones = o.tones;
    c.symbols = symbols;
    c.E.assign(o.E.begin(), o.E.begin() + static_cast<std::ptrdiff_t>(symbols * m));
    if (o.mag.size() >= symbols * m) {
        c.mag.assign(o.mag.begin(), o.mag.begin() + static_cast<std::ptrdiff_t>(symbols * m));
    }
    c.s2 = o.s2;
    if (o.s2_sym.size() >= symbols) {
        c.s2_sym.assign(o.s2_sym.begin(), o.s2_sym.begin() + static_cast<std::ptrdiff_t>(symbols));
    }
    c.a2 = o.a2;
    if (c.mag.size() != c.E.size()) return {};
    return c;
}

std::mutex g_table_mutex;

}  // namespace

bool McDpskDataCombiner::enabled() {
    static const bool on = [] {
        const char* v = std::getenv("ULTRA_MCDPSK_DATA_COMBINE");
        return !(v && v[0] == '0' && v[1] == '\0');
    }();
    return on;
}

const std::vector<uint8_t>& McDpskDataCombiner::turnEndFlipPattern(int codewords, CodeRate rate,
                                                                   Modulation modulation) {
    static std::map<GeometryKey, std::vector<uint8_t>> cache;
    std::lock_guard<std::mutex> lock(g_table_mutex);
    auto& slot = cache[keyOf(codewords, rate, modulation)];
    if (!slot.empty()) return slot;
    const uint8_t base = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
    const auto a = mcf::encode(probeFrame(codewords, rate, base), codewords, rate, modulation);
    const auto b = mcf::encode(probeFrame(codewords, rate, toggledTurnEnd(base)), codewords, rate,
                               modulation);
    const size_t bits = static_cast<size_t>(mcf::airBitsFor(codewords, modulation));
    if (!a || !b || a->size() * 8 < bits || b->size() * 8 < bits) return slot;
    slot.resize(bits);
    for (size_t i = 0; i < bits; ++i) {
        const int sh = 7 - static_cast<int>(i % 8);
        slot[i] = static_cast<uint8_t>((((*a)[i / 8] ^ (*b)[i / 8]) >> sh) & 1u);
    }
    return slot;
}

const std::vector<uint32_t>& McDpskDataCombiner::parityPositions(int codewords, CodeRate rate,
                                                                 Modulation modulation) {
    static std::map<GeometryKey, std::vector<uint32_t>> cache;
    std::lock_guard<std::mutex> lock(g_table_mutex);
    auto& slot = cache[keyOf(codewords, rate, modulation)];
    if (!slot.empty()) return slot;
    const size_t info = mcf::infoBytesFor(codewords, rate);
    if (info == 0) return slot;
    const int K = fec::turbo::infoBitsForBytes(info);
    const int N = mcf::airBitsFor(codewords, modulation);
    const auto& t = fec::turbo::tables(K, N);
    // Encoder 2's parity, decoder slots [2K, 3K): see the header (encoder 1 reads the frame's fields
    // in order, and two early-field differences give it the same periodic parity difference).
    const uint32_t lo = 2u * static_cast<uint32_t>(K), hi = 3u * static_cast<uint32_t>(K);
    for (size_t p = 0; p < t.air_slot.size(); ++p) {
        if (t.air_slot[p] >= lo && t.air_slot[p] < hi) slot.push_back(static_cast<uint32_t>(p));
    }
    return slot;
}

double McDpskDataCombiner::identityZ(const std::vector<float>& a, const std::vector<float>& b,
                                     const std::vector<uint8_t>& flip,
                                     const std::vector<uint32_t>& positions) {
    double sum = 0.0, var = 0.0;
    for (const uint32_t p : positions) {
        if (p >= a.size() || p >= b.size()) continue;
        const double ta = std::tanh(0.5 * static_cast<double>(a[p]));
        double tb = std::tanh(0.5 * static_cast<double>(b[p]));
        if (p < flip.size() && flip[p]) tb = -tb;
        sum += ta * tb;
        var += ta * ta * tb * tb;
    }
    return var > 0.0 ? sum / std::sqrt(var) : 0.0;
}

std::vector<float> McDpskDataCombiner::combine(const Cluster& c, const Copy* extra, size_t skip) {
    std::vector<const Copy*> group;
    for (size_t k = 0; k < c.copies.size(); ++k) {
        if (k != skip) group.push_back(&c.copies[k]);
    }
    if (extra) group.push_back(extra);
    if (group.empty()) return {};
    const size_t bits = airBits(c.g);
    // Every copy's `flipped` is relative to copies[0], whose codeword the result is in.
    const auto& flip = turnEndFlipPattern(c.g.codewords, c.g.rate, c.g.modulation);

    bool joint = isMfskModulation(c.g.modulation);
    for (const Copy* k : group) joint = joint && hasObservation(k->mfsk);
    if (joint) {
        // jointMfskSoftBits labels the tones by its FIRST copy's codeword (the group's lead): each
        // other copy whose flag differs from the lead's gets the pattern's tone mask, and the bits
        // are flipped back to copies[0]'s codeword when the lead's flag differs from it.
        const int bps = static_cast<int>(getBitsPerSymbol(c.g.modulation));
        const size_t symbols = bits / static_cast<size_t>(bps);
        const std::vector<uint8_t> tone_mask = toneMaskOf(flip, bps, symbols);
        const std::vector<uint8_t> no_mask(symbols, 0);
        const bool lead_flipped = group[0]->flipped;
        std::vector<const MultiCarrierDPSKDemodulator::MfskObservation*> obs;
        std::vector<const std::vector<uint8_t>*> masks;
        for (const Copy* k : group) {
            obs.push_back(&k->mfsk);
            masks.push_back(k->flipped != lead_flipped ? &tone_mask : &no_mask);
        }
        auto soft = MultiCarrierDPSKDemodulator::jointMfskSoftBits(obs, bps, &masks);
        if (soft.size() < bits) return {};
        soft.resize(bits);
        return lead_flipped ? flippedSoft(soft, flip) : soft;
    }

    std::vector<float> sum(bits, 0.0f);
    for (const Copy* k : group) {
        if (k->soft.size() < bits) return {};
        for (size_t i = 0; i < bits; ++i) {
            const bool f = k->flipped && i < flip.size() && flip[i];
            sum[i] += f ? -k->soft[i] : k->soft[i];
        }
    }
    return sum;
}

void McDpskDataCombiner::rebase(Cluster& c) {
    if (c.copies.empty()) {
        c.combined.clear();
        return;
    }
    if (c.copies[0].flipped) {
        for (auto& k : c.copies) k.flipped = !k.flipped;
    }
    c.combined = combine(c, nullptr, SIZE_MAX);
}

void McDpskDataCombiner::expire(uint64_t now) {
    auto old = [now](uint64_t pos) { return now > pos && now - pos > kWindowSamples; };
    for (auto& c : clusters_) {
        const size_t before = c.copies.size();
        c.copies.erase(std::remove_if(c.copies.begin(), c.copies.end(),
                                      [&](const Copy& k) { return old(k.pos); }),
                       c.copies.end());
        if (c.copies.size() != before) rebase(c);
    }
    clusters_.erase(std::remove_if(clusters_.begin(), clusters_.end(),
                                   [](const Cluster& c) { return c.copies.empty(); }),
                    clusters_.end());
}

void McDpskDataCombiner::dropSameReception(const Geometry& g, uint64_t now) {
    auto same = [now](uint64_t pos) {
        const uint64_t d = now > pos ? now - pos : pos - now;
        return d < kSameReceptionSamples;
    };
    for (auto& c : clusters_) {
        if (!(c.g == g)) continue;
        const size_t before = c.copies.size();
        c.copies.erase(std::remove_if(c.copies.begin(), c.copies.end(),
                                      [&](const Copy& k) { return same(k.pos); }),
                       c.copies.end());
        if (c.copies.size() != before) rebase(c);
    }
    clusters_.erase(std::remove_if(clusters_.begin(), clusters_.end(),
                                   [](const Cluster& c) { return c.copies.empty(); }),
                    clusters_.end());
}

void McDpskDataCombiner::enforceCapacity() {
    while (heldCopies() > kMaxCopies && !clusters_.empty()) {
        // The cluster whose newest copy is oldest goes first.
        auto newest = [](const Cluster& c) {
            uint64_t p = 0;
            for (const auto& k : c.copies) p = std::max(p, k.pos);
            return p;
        };
        auto it = std::min_element(clusters_.begin(), clusters_.end(),
                                   [&](const Cluster& a, const Cluster& b) {
                                       return newest(a) < newest(b);
                                   });
        clusters_.erase(it);
    }
}

size_t McDpskDataCombiner::heldCopies() const {
    size_t n = 0;
    for (const auto& c : clusters_) n += c.copies.size();
    return n;
}

void McDpskDataCombiner::clear() { clusters_.clear(); }

void McDpskDataCombiner::noteDecoded(const Geometry& g, const Bytes& v2_frame,
                                     uint64_t /*stream_pos*/) {
    if (!enabled() || g.codewords <= 0 || clusters_.empty()) return;
    const size_t bits = airBits(g);
    const auto air = mcf::encode(v2_frame, g.codewords, g.rate, g.modulation);
    if (!air || air->size() * 8 < bits) return;
    const std::vector<float> ref = llrsOf(*air, bits);
    // Held copies of this frame (either end-of-turn flag) are done. A cluster of another frame
    // dropped by chance (kDropZ) only loses its copies.
    const auto& flip = turnEndFlipPattern(g.codewords, g.rate, g.modulation);
    const auto& parity = parityPositions(g.codewords, g.rate, g.modulation);
    clusters_.erase(std::remove_if(clusters_.begin(), clusters_.end(),
                                   [&](const Cluster& c) {
                                       if (!(c.g == g) || c.combined.size() < bits) return false;
                                       const double z0 = identityZ(ref, c.combined, {}, parity);
                                       const double z1 = identityZ(ref, c.combined, flip, parity);
                                       return std::max(z0, z1) >= kDropZ;
                                   }),
                    clusters_.end());
}

McDpskDataCombiner::Outcome McDpskDataCombiner::onFailed(
    const Geometry& g, const std::vector<float>& soft,
    const MultiCarrierDPSKDemodulator::MfskObservation* mfsk, uint64_t stream_pos) {
    Outcome out;
    if (!enabled() || g.codewords <= 0) return out;
    const size_t bits = airBits(g);
    if (bits == 0 || soft.size() < bits) return out;
    const auto& flip = turnEndFlipPattern(g.codewords, g.rate, g.modulation);
    const auto& parity = parityPositions(g.codewords, g.rate, g.modulation);
    if (flip.size() != bits || parity.empty()) return out;

    expire(stream_pos);
    dropSameReception(g, stream_pos);

    Copy fresh;
    fresh.soft.assign(soft.begin(), soft.begin() + static_cast<std::ptrdiff_t>(bits));
    fresh.pos = stream_pos;
    if (mfsk && isMfskModulation(g.modulation)) {
        const size_t symbols = bits / static_cast<size_t>(getBitsPerSymbol(g.modulation));
        fresh.mfsk = cutObservation(*mfsk, symbols);
    }

    // The held frames this copy may be, most likely first (each as sent and with the end-of-turn
    // flag flipped).
    struct Candidate {
        size_t index;
        double z;
        bool flipped;
    };
    std::vector<Candidate> candidates;
    for (size_t i = 0; i < clusters_.size(); ++i) {
        const Cluster& c = clusters_[i];
        if (!(c.g == g) || c.combined.size() < bits) continue;
        const double z0 = identityZ(c.combined, fresh.soft, {}, parity);
        const double z1 = identityZ(c.combined, fresh.soft, flip, parity);
        candidates.push_back({i, std::max(z0, z1), z1 > z0});
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.z > b.z; });
    if (!candidates.empty()) out.z = candidates[0].z;

    // The CRC decides: a combined decode of the likeliest clusters, and for the likeliest one each
    // leave-one-out (a copy taken in a deep fade can carry confidently wrong LLRs).
    auto tryDecode = [&](const Cluster& c, bool flipped, size_t skip) -> bool {
        Copy probe;
        probe.soft = fresh.soft;
        probe.mfsk = fresh.mfsk;
        probe.flipped = flipped;
        const auto soft_c = combine(c, &probe, skip);
        if (soft_c.size() < bits) return false;
        auto d = mcf::decode(soft_c, g.codewords, g.rate, g.modulation, g.src_hash, g.dst_hash);
        if (!d.ok) return false;
        // The NEW copy must carry the decoded frame (INV-HANDSHAKE-COMBINE-001's guard): held
        // copies of one frame must not decode as it when another frame arrives.
        const auto air = mcf::encode(d.v2_frame, g.codewords, g.rate, g.modulation);
        if (!air) return false;
        const double carries = identityZ(llrsOf(*air, bits), fresh.soft,
                                         flipped ? flip : std::vector<uint8_t>{}, parity);
        if (carries < kCopyCarriesZ) return false;
        // Decoded in copies[0]'s codeword: hand it up with the NEW copy's end-of-turn flag.
        out.ok = true;
        out.v2_frame = flipped ? withToggledTurnEnd(d.v2_frame) : d.v2_frame;
        out.copies = static_cast<int>(c.copies.size()) + 1 - (skip < c.copies.size() ? 1 : 0);
        return true;
    };
    for (size_t r = 0; r < candidates.size() && r < kTryClusters; ++r) {
        const Candidate& cand = candidates[r];
        if (cand.z < kTryZ) break;
        const Cluster& c = clusters_[cand.index];
        bool done = tryDecode(c, cand.flipped, SIZE_MAX);
        for (size_t k = 0; !done && r == 0 && c.copies.size() >= 2 && k < c.copies.size(); ++k) {
            done = tryDecode(c, cand.flipped, k);
        }
        if (done) {
            out.z = cand.z;
            clusters_.erase(clusters_.begin() + static_cast<std::ptrdiff_t>(cand.index));
            return out;
        }
    }

    // Several likely clusters may be ONE frame whose weak copies never cleared kJoinZ with each other
    // (each alone too faint to recognise the next). Their union with the new copy, in the NEW copy's
    // codeword (copy k of a cluster matched with flip f is flipped by k.flipped XOR f), decodes when
    // they are; the CRC judges, and the clusters it used are retired. Measured (McDpskDataCombining,
    // 4 copies at ~2.5 dB under one copy's threshold): 50-67 % recovered without it, oracle 100 %.
    {
        Cluster u;
        u.g = g;
        Copy lead;
        lead.soft = fresh.soft;
        lead.mfsk = fresh.mfsk;
        u.copies.push_back(std::move(lead));
        std::vector<size_t> used;
        for (const Candidate& cand : candidates) {
            if (cand.z < kTryZ) break;
            const Cluster& c = clusters_[cand.index];
            if (u.copies.size() + c.copies.size() > kMaxCopiesPerCluster) continue;
            for (const Copy& k : c.copies) {
                Copy m = k;
                m.flipped = k.flipped != cand.flipped;
                u.copies.push_back(std::move(m));
            }
            used.push_back(cand.index);
        }
        if (used.size() >= 2) {
            const auto soft_u = combine(u, nullptr, SIZE_MAX);
            auto d = soft_u.size() >= bits
                         ? mcf::decode(soft_u, g.codewords, g.rate, g.modulation, g.src_hash, g.dst_hash)
                         : mcf::DecodeResult{};
            const auto air = d.ok ? mcf::encode(d.v2_frame, g.codewords, g.rate, g.modulation)
                                  : std::optional<Bytes>{};
            if (air && identityZ(llrsOf(*air, bits), fresh.soft, {}, parity) >= kCopyCarriesZ) {
                out.ok = true;
                out.v2_frame = d.v2_frame;  // in the new copy's codeword: its own flag
                out.copies = static_cast<int>(u.copies.size());
                std::sort(used.begin(), used.end(), std::greater<size_t>());
                for (size_t i : used) clusters_.erase(clusters_.begin() + static_cast<std::ptrdiff_t>(i));
                return out;
            }
        }
    }

    // Nothing decoded: the copy joins the likeliest frame when the match is clear, else waits alone.
    if (!candidates.empty() && candidates[0].z >= kJoinZ) {
        Cluster& c = clusters_[candidates[0].index];
        fresh.flipped = candidates[0].flipped;
        if (c.copies.size() >= kMaxCopiesPerCluster) c.copies.erase(c.copies.begin());
        c.copies.push_back(std::move(fresh));
        rebase(c);
        out.joined = true;
    } else {
        Cluster c;
        c.g = g;
        c.copies.push_back(std::move(fresh));
        rebase(c);
        clusters_.push_back(std::move(c));
    }
    out.stored = true;
    enforceCapacity();
    return out;
}

}  // namespace ultra
