#pragma once

#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "fec/codec.hpp"

namespace ultra::rx {

// One pinned signature search, even if refused and superseded by another
// reading. Margin in nats, empty only when no score exists (fec::DecodeOutcome).
struct SignatureReading {
    fec::CodeSpec code;
    std::optional<double> margin;
    bool operator==(const SignatureReading&) const = default;
};

// The robust decoding a push ran. The time guard prices only reads and rereads.
// Chirps, candidates and signatures are diagnostic. The guard uses the modem's decode
// costs (its RobustCostTable row): each chain's first decode with the read it decodes (read) and
// each later pass (pass: its reread and, unless the reread moved no soft bit, its decode), over
// every shape tried, CFO reading, chain and join.
struct DecodeWork {
    std::size_t reads = 0;
    std::size_t rereads = 0;
    std::size_t chirps = 0;      // detector reports, including ones inside a decoded frame
    std::size_t candidates = 0;  // shapes tried on the first frame of a chirp
    // Chirpless windows (S7): LTS candidates admitted; read as the descriptor (each at most once);
    // those reads' FEC decodes, the primary and then any retries; member-zero reads under the
    // second hypothesis.
    std::size_t structure_candidates = 0;
    std::size_t structure_reads = 0;
    std::size_t structure_primaries = 0;
    std::size_t structure_retries = 0;
    std::size_t structure_hypotheses = 0;
    std::vector<SignatureReading> signatures{};
    bool operator==(const DecodeWork&) const = default;
    // Two pushes' work as one: the counts summed, the readings in order.
    DecodeWork& operator+=(const DecodeWork& other) {
        reads += other.reads;
        rereads += other.rereads;
        chirps += other.chirps;
        candidates += other.candidates;
        structure_candidates += other.structure_candidates;
        structure_reads += other.structure_reads;
        structure_primaries += other.structure_primaries;
        structure_retries += other.structure_retries;
        structure_hypotheses += other.structure_hypotheses;
        signatures.insert(signatures.end(), other.signatures.begin(), other.signatures.end());
        return *this;
    }

    // Every count to 0 (a count added later included: Codex on #360, the structure counts were
    // left out and every push re-charged the earlier ones), the readings' storage kept.
    void clear() {
        std::vector<SignatureReading> kept = std::move(signatures);
        kept.clear();
        *this = DecodeWork{};
        signatures = std::move(kept);
    }
};

}  // namespace ultra::rx
