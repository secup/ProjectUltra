#pragma once

#include <cstddef>
#include <optional>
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
    std::vector<SignatureReading> signatures{};
    bool operator==(const DecodeWork&) const = default;
    // Two pushes' work as one: the counts summed, the readings in order.
    DecodeWork& operator+=(const DecodeWork& other) {
        reads += other.reads;
        rereads += other.rereads;
        chirps += other.chirps;
        candidates += other.candidates;
        signatures.insert(signatures.end(), other.signatures.begin(), other.signatures.end());
        return *this;
    }

    void clear() {
        reads = rereads = chirps = candidates = 0;
        signatures.clear();
    }
};

}  // namespace ultra::rx
