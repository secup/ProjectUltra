#include "ultra/fec.hpp"
#include "ldpc_802_11n.hpp"
#include <random>
#include <algorithm>

namespace ultra {

/**
 * LDPC Encoder
 *
 * Every rate with a base matrix (ldpc_802_11n.hpp: the IEEE 802.11n R1/2, R2/3, R3/4, R5/6 and the
 * custom QC R1/4, Z=27, n=648): H = [A | B], systematic encoding parity = B^{-1} * A * info (mod 2),
 * B^{-1}*A precomputed at construction via Gaussian elimination.
 *
 * A rate without a base matrix (R1/3, R7/8: never selected or forced, v2::isImplementedCodeRate)
 * gets a random PRNG-based H = [H_data | I] at the R1/2 geometry (ldpc_rate_blocks.hpp), parity =
 * H_data * info directly.
 */

namespace {

using ldpc_802_11n::CodeParams;

} // anonymous namespace

struct LDPCEncoder::Impl {
    CodeRate rate;
    int lifting_size;
    CodeParams params;

    // Encoding matrix: for each parity bit i, encoding_rows[i] lists which
    // info bit indices to XOR together to produce parity bit i.
    //
    // For a base-matrix code: derived from B^{-1} * A via Gaussian elimination
    // For the random code (no base matrix): same as H_data rows (since H = [H_data | I])
    std::vector<std::vector<int>> encoding_rows;

    Impl(CodeRate r, int Z) : rate(r), lifting_size(Z), params(ldpc_802_11n::codeParams(r, Z)) {
        buildMatrix();
    }

    void buildMatrix() {
        int k = params.info_bits;
        int m = params.parity_bits;

        // The rate's base matrix (every rate a frame uses has one)
        const int* base_data = ldpc_802_11n::getBaseData(rate);
        if (base_data) {
            auto expanded = ldpc_802_11n::expand(rate, lifting_size);
            encoding_rows = std::move(expanded.enc_rows);
            return;
        }

        // Fallback for a rate without a base matrix: random PRNG-based construction
        // This produces H = [H_data | I] where encoding_rows = H_data rows
        encoding_rows.clear();
        encoding_rows.resize(m);

        std::mt19937 rng(0x12345678 + static_cast<int>(rate));

        int target_check_degree = 4;
        int target_var_degree = std::max(3, (target_check_degree * m) / k);
        target_var_degree = std::min(target_var_degree, m / 2);

        std::vector<int> check_degrees(m, 0);
        int max_check_degree = target_check_degree + 2;

        for (int j = 0; j < k; ++j) {
            std::vector<int> available_checks;
            for (int i = 0; i < m; ++i) {
                if (check_degrees[i] < max_check_degree) {
                    available_checks.push_back(i);
                }
            }

            // Fisher-Yates shuffle (deterministic across platforms)
            for (size_t i = available_checks.size(); i > 1; --i) {
                size_t j = rng() % i;
                std::swap(available_checks[i - 1], available_checks[j]);
            }
            int connections = std::min(target_var_degree, static_cast<int>(available_checks.size()));

            for (int d = 0; d < connections; ++d) {
                int check = available_checks[d];
                encoding_rows[check].push_back(j);
                check_degrees[check]++;
            }
        }

        // Ensure every check has at least one connection
        for (int i = 0; i < m; ++i) {
            if (encoding_rows[i].empty()) {
                int j = rng() % k;
                encoding_rows[i].push_back(j);
            }
        }
    }
};

LDPCEncoder::LDPCEncoder(CodeRate rate, int lifting_size)
    : impl_(std::make_unique<Impl>(rate, lifting_size)) {}

LDPCEncoder::~LDPCEncoder() = default;

Bytes LDPCEncoder::encode(ByteSpan data) {
    // Handle multi-block encoding for data larger than one LDPC block
    // IMPORTANT: We work at bit-level to avoid losing bits at block boundaries
    // when k is not a multiple of 8 (e.g., k=486 bits = 60.75 bytes)

    int k = impl_->params.info_bits;
    int n = k + impl_->params.parity_bits;

    // Convert entire input to bits
    std::vector<uint8_t> all_bits;
    all_bits.reserve(data.size() * 8);
    for (uint8_t byte : data) {
        for (int b = 7; b >= 0; --b) {
            all_bits.push_back((byte >> b) & 1);
        }
    }

    // Encode k bits at a time
    Bytes output;
    size_t bit_offset = 0;

    while (bit_offset < all_bits.size()) {
        // Extract k info bits for this block (pad with zeros if needed at the end)
        std::vector<uint8_t> info_bits(k, 0);
        for (int j = 0; j < k && bit_offset + j < all_bits.size(); ++j) {
            info_bits[j] = all_bits[bit_offset + j];
        }

        // Calculate parity bits using the encoding matrix
        int m = impl_->params.parity_bits;
        std::vector<uint8_t> parity(m, 0);
        for (int i = 0; i < m; ++i) {
            uint8_t sum = 0;
            for (int j : impl_->encoding_rows[i]) {
                sum ^= info_bits[j];
            }
            parity[i] = sum;
        }

        // Combine info + parity into codeword bits
        std::vector<uint8_t> codeword(n);
        std::copy(info_bits.begin(), info_bits.end(), codeword.begin());
        std::copy(parity.begin(), parity.end(), codeword.begin() + k);

        // Convert codeword bits to bytes
        uint8_t byte = 0;
        int bit_count = 0;
        for (uint8_t bit : codeword) {
            byte = (byte << 1) | bit;
            ++bit_count;
            if (bit_count == 8) {
                output.push_back(byte);
                byte = 0;
                bit_count = 0;
            }
        }
        if (bit_count > 0) {
            output.push_back(byte << (8 - bit_count));
        }

        bit_offset += k;  // Advance by exactly k bits (not k_bytes)
    }

    return output;
}

void LDPCEncoder::setRate(CodeRate rate) {
    // Skip rebuild if rate hasn't changed. See LDPCDecoder::setRate for
    // why this matters — same hot-path issue on the encoder side.
    if (impl_->rate == rate) return;
    impl_->rate = rate;
    impl_->params = ldpc_802_11n::codeParams(rate, impl_->lifting_size);
    impl_->buildMatrix();
}

} // namespace ultra
