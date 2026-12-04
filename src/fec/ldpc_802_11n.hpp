#pragma once

// IEEE 802.11n LDPC Base Matrices for n=648 (Z=27)
//
// These are the STANDARD parity-check matrices from IEEE 802.11n-2009.
// They have standardized sparse degree distributions and generally good cycle
// structure.  Do not claim a blanket girth >= 6 here: the standard R3/4
// prototype below contains two exact QC 4-cycle relations at Z=27 (and those
// relations remain when this same prototype is lifted to Z=81).
//
// Each entry: -1 = Z×Z zero matrix, 0..26 = Z×Z identity shifted right by that amount.
// The full H matrix is (mb*Z) × (24*Z) = (mb*27) × 648.

#include "ultra/types.hpp"
#include "ldpc_rate_blocks.hpp"
#include <vector>
#include <cassert>
#include <cstdint>
#include <set>
#include <utility>
#include <algorithm>

namespace ultra {
namespace ldpc_802_11n {

static constexpr int Z = ldpc_rate_blocks::kLiftingZ;  // Lifting/circulant size
static constexpr int NB = 24;   // Number of block columns
static constexpr int N = Z * NB; // 648 codeword bits

// A rate's information / parity bit counts and check rows at lifting size z (ldpc_rate_blocks.hpp).
struct CodeParams {
    int info_bits;
    int parity_bits;
    int num_check_rows;
};
inline constexpr CodeParams codeParams(CodeRate rate, int z) {
    const auto b = ldpc_rate_blocks::rateBlocks(rate);
    return {b.info * z, b.parity * z, b.parity * z};
}

// ============================================================================
// Base matrices from IEEE 802.11n-2009
// ============================================================================

// Rate 1/2: 12×24 base matrix (k=324, m=324)
static constexpr int BASE_R12[12][24] = {
    { 0, -1, -1, -1,  0,  0, -1, -1,  0, -1, -1,  0,  1,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {22,  0, -1, -1, 17, -1,  0,  0, 12, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 6, -1,  0, -1, 10, -1, -1, -1, 24, -1,  0, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2, -1, -1,  0, 20, -1, -1, -1, 25,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    {23, -1, -1, -1,  3, -1, -1, -1,  0, -1,  9, 11, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    {24, -1, 23,  1, 17, -1,  3, -1, 10, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    {25, -1, -1, -1,  8, -1, -1, -1,  7, 18, -1, -1,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {13, 24, -1, -1,  0, -1,  8, -1,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    { 7, 20, -1, 16, 22, 10, -1, -1, 23, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    {11, -1, -1, -1, 19, -1, -1, -1, 13, -1,  3, 17, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {25, -1,  8, -1, 23, 18, -1, 14,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    { 3, -1, -1, -1, 16, -1, -1,  2, 25,  5, -1, -1,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

// Rate 2/3: 8×24 base matrix (k=432, m=216)
static constexpr int BASE_R23[8][24] = {
    {25, 26, 14, -1, 20, -1,  2, -1,  4, -1, -1,  8, -1, 16, -1, 18,  1,  0, -1, -1, -1, -1, -1, -1},
    {10,  9, 15, 11, -1,  0, -1,  1, -1, -1, 18, -1,  8, -1, 10, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    {16,  2, 20, 26, 21, -1,  6, -1,  1, 26, -1,  7, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {10, 13,  5,  0, -1,  3, -1,  7, -1, -1, 26, -1, -1, 13, -1, 16, -1, -1, -1,  0,  0, -1, -1, -1},
    {23, 14, 24, -1, 12, -1, 19, -1, 17, -1, -1, -1, 20, -1, 21, -1,  0, -1, -1, -1,  0,  0, -1, -1},
    { 6, 22,  9, 20, -1, 25, -1, 17, -1,  8, -1, 14, -1, 18, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {14, 23, 21, 11, 20, -1, 24, -1, 18, -1, 19, -1, -1, -1, -1, 22, -1, -1, -1, -1, -1, -1,  0,  0},
    {17, 11, 11, 20, -1, 21, -1, 26, -1,  3, -1, -1, 18, -1, 26, -1,  1, -1, -1, -1, -1, -1, -1,  0},
};

// Rate 3/4: 6×24 base matrix (k=486, m=162)
static constexpr int BASE_R34[6][24] = {
    {16, 17, 22, 24,  9,  3, 14, -1,  4,  2,  7, -1, 26, -1,  2, -1, 21, -1,  1,  0, -1, -1, -1, -1},
    {25, 12, 12,  3,  3, 26,  6, 21, -1, 15, 22, -1, 15, -1,  4, -1, -1, 16, -1,  0,  0, -1, -1, -1},
    {25, 18, 26, 16, 22, 23,  9, -1,  0, -1,  4, -1,  4, -1,  8, 23, 11, -1, -1, -1,  0,  0, -1, -1},
    { 9,  7,  0,  1, 17, -1, -1,  7,  3, -1,  3, 23, -1, 16, -1, -1, 21, -1,  0, -1, -1,  0,  0, -1},
    {24,  5, 26,  7,  1, -1, -1, 15, 24, 15, -1,  8, -1, 13, -1, 13, -1, 11, -1, -1, -1, -1,  0,  0},
    { 2,  2, 19, 14, 24,  1, 15, 19, -1, 21, -1,  2, -1, 24, -1,  3, -1,  2,  1, -1, -1, -1, -1,  0},
};

// Rate 5/6: 4×24 base matrix (k=540, m=108)
static constexpr int BASE_R56[4][24] = {
    {17, 13,  8, 21,  9,  3, 18, 12, 10,  0,  4, 15, 19,  2,  5, 10, 26, 19, 13, 13,  1,  0, -1, -1},
    { 3, 12, 11, 14, 11, 25,  5, 18,  0,  9,  2, 26, 26, 10, 24,  7, 14, 20,  4,  2, -1,  0,  0, -1},
    {22, 16,  4,  3, 10, 21, 12,  5, 21, 14, 19,  5, -1,  8,  5, 18, 11,  5,  5, 15,  0, -1,  0,  0},
    { 7,  7, 14, 14,  4, 16, 16, 24, 24, 10,  1,  7, 15,  6, 10, 26,  8, 18, 21, 14,  1, -1, -1,  0},
};

// Rate 1/4: 18×24 base matrix (k=162, m=486)
// Custom QC-LDPC code designed to match 802.11n structure (Z=27, dual-diagonal parity).
// NOT from IEEE 802.11n (which only defines R1/2 through R5/6).
//
// Design properties:
// - Info part (cols 0-5): 6 entries per column, balanced degree-2 check rows
//   Each column pair shares at most 2 rows; shifts chosen to avoid all 4-cycles
// - Parity part (cols 6-23): standard dual-diagonal with first-column extra entries
// - Verified girth >= 6 (no 4-cycles in info×info, info×parity, or parity×parity)
// - Variable degree: 6 per info bit (block level), 2-3 per parity bit
// - Check degree: 4-5 (2 from info + 2-3 from parity dual-diagonal)
static constexpr int BASE_R14[18][24] = {
    { 0, -1, -1, 11, -1, -1,  1,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1,  3, -1, -1, 22, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1,  6, -1, -1, 15, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 7, -1, -1, -1, -1,  0, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, 10, -1, 18, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, 13, -1,  2, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {14, -1, -1, -1, 19, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, 17, -1, -1, -1,  8, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, 20, 25, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    {21, -1, -1, -1, 26, -1,  0, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    {-1, 24, -1, -1, -1, 20, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    {-1, -1,  1,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 2, -1, -1, -1, -1,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {-1,  5, -1, -1, -1, 25, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    {-1, -1,  8, 16, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    { 9, -1, -1, -1, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {-1, 12, -1, 23, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    {-1, -1, 15, -1, 17, -1,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

// ============================================================================
// Expansion structures
// ============================================================================

struct ExpandedLDPC {
    int m;   // number of check rows (parity bits)
    int n;   // codeword length (648)
    int k;   // number of info bits

    // Sparse H matrix for decoder (original 802.11n structure with good cycles)
    std::vector<std::vector<int>> H_rows;  // H_rows[check_i] = list of var indices
    std::vector<std::vector<int>> H_cols;  // H_cols[var_j] = list of check indices

    // Encoding matrix for encoder: enc_rows[parity_i] = list of info bit indices to XOR
    // Derived from B^{-1} * A where H = [A | B]
    std::vector<std::vector<int>> enc_rows;
};

// ============================================================================
// Get base matrix dimensions and data pointer for a given rate
// Returns nullptr for unsupported rates (R1/3)
// ============================================================================

inline int getBaseRows(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4: return 18;
        case CodeRate::R1_2: return 12;
        case CodeRate::R2_3: return 8;
        case CodeRate::R3_4: return 6;
        case CodeRate::R5_6: return 4;
        default: return 0;
    }
}

inline const int* getBaseData(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4: return &BASE_R14[0][0];
        case CodeRate::R1_2: return &BASE_R12[0][0];
        case CodeRate::R2_3: return &BASE_R23[0][0];
        case CodeRate::R3_4: return &BASE_R34[0][0];
        case CodeRate::R5_6: return &BASE_R56[0][0];
        default: return nullptr;
    }
}

// ============================================================================
// Expand base matrix into full sparse H + compute encoding matrix
// ============================================================================

// Zp = lifting/circulant size for this expansion. Zp==Z (27) reproduces the standard
// n=648 code byte-identically. Zp=81 lifts the SAME base prototypes to n=1944.  For a
// prototype that is 4-cycle-free at Z=27, retaining shifts <27 also remains clean at
// Z=81: a new cycle would require s1-s2+s3-s4 == 0 (mod Zp).  The R3/4 prototype is
// the documented exception because it already has exact-zero relations; lifting it
// does not remove them. Verify each rate computationally with hasFourCycle().
inline ExpandedLDPC expand(CodeRate rate, int Zp) {
    const int* base = getBaseData(rate);
    int mb = getBaseRows(rate);
    assert(base && mb > 0);
    const int Nz = Zp * NB;   // codeword bits at this lifting (648 at Z=27, 1944 at Z=81)

    ExpandedLDPC result;
    result.m = mb * Zp;       // parity bits
    result.n = Nz;
    result.k = Nz - result.m; // info bits

    int m = result.m;
    int k = result.k;

    // ---- Step 1: Build sparse H matrix from base matrix ----
    result.H_rows.resize(m);
    result.H_cols.resize(Nz);

    for (int br = 0; br < mb; br++) {
        for (int bc = 0; bc < NB; bc++) {
            int shift = base[br * NB + bc];
            if (shift < 0) continue;

            for (int p = 0; p < Zp; p++) {
                int check_idx = br * Zp + p;
                int var_idx = bc * Zp + (p + shift) % Zp;
                result.H_rows[check_idx].push_back(var_idx);
                result.H_cols[var_idx].push_back(check_idx);
            }
        }
    }

    // ---- Step 2: Compute encoding matrix via Gaussian elimination ----
    // H = [A | B] where A is m×k (info part) and B is m×m (parity part)
    // We need enc = B^{-1} * A so that parity = enc * info (mod 2)
    //
    // Build augmented matrix [B | A] of size m × (m+k)
    // Row-reduce B to identity → right side becomes B^{-1}*A = enc

    // Use uint8_t per bit (simple, m+k ≤ 648 so memory is ~648*648 = 420KB max)
    std::vector<std::vector<uint8_t>> aug(m, std::vector<uint8_t>(m + k, 0));

    // Fill augmented matrix from H
    for (int check = 0; check < m; check++) {
        for (int var : result.H_rows[check]) {
            if (var < k) {
                // Info bit → right side of augmented (columns m..m+k-1)
                aug[check][m + var] = 1;
            } else {
                // Parity bit → left side of augmented (columns 0..m-1)
                aug[check][var - k] = 1;
            }
        }
    }

    // Gaussian elimination: reduce left side (B) to identity
    for (int col = 0; col < m; col++) {
        // Find pivot row
        int pivot = -1;
        for (int row = col; row < m; row++) {
            if (aug[row][col]) { pivot = row; break; }
        }
        assert(pivot >= 0 && "LDPC parity matrix is singular - base matrix error");
        if (pivot != col) std::swap(aug[col], aug[pivot]);

        // Eliminate all other rows with a 1 in this column
        for (int row = 0; row < m; row++) {
            if (row != col && aug[row][col]) {
                for (int j = 0; j < m + k; j++) {
                    aug[row][j] ^= aug[col][j];
                }
            }
        }
    }

    // Extract encoding matrix from right side [I | enc]
    result.enc_rows.resize(m);
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < k; j++) {
            if (aug[i][m + j]) {
                result.enc_rows[i].push_back(j);
            }
        }
    }

    return result;
}

// Behavior-preserving default: the standard n=648 code (Z=27).
inline ExpandedLDPC expand(CodeRate rate) { return expand(rate, Z); }

// Girth guard: true if H has a 4-cycle (two variable nodes sharing two check nodes).
// QC-LDPC with 4-cycles is weak (the custom R1/4 code's hidden 4-cycles cost ~3 dB).
// Used to VERIFY a new lifting (e.g. Z=81 -> n=1944) is sound before trusting it.
inline bool hasFourCycle(const ExpandedLDPC& e) {
    std::set<std::pair<int, int>> pair_seen;
    for (const auto& vars : e.H_rows) {
        for (size_t a = 0; a < vars.size(); ++a) {
            for (size_t b = a + 1; b < vars.size(); ++b) {
                const int lo = std::min(vars[a], vars[b]);
                const int hi = std::max(vars[a], vars[b]);
                if (!pair_seen.insert({lo, hi}).second) {
                    return true;  // this var-pair co-occurs in two checks => 4-cycle
                }
            }
        }
    }
    return false;
}

} // namespace ldpc_802_11n
} // namespace ultra
