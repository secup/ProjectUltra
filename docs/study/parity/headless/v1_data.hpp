#pragma once

#include <cstddef>
#include <ostream>
#include <span>
#include <stdexcept>

#include "v1_card.hpp"

namespace ultra::parity {

// Key-down indexes all of this station's levels.csv rows, controls included.
// Member indexes the DATA frames in that key-down. Both start at zero.
// Key-down times are 48 kHz samples. A missing playout report leaves both
// endpoints at -1. Even a reported end can lie beyond the verdict cutoff.
inline constexpr char kV1DataHeader[] =
    "station,key_down,queued,samples,frame_start,frame_end,completed,member,members,seq,"
    "waveform,modulation,rate,codewords,symbol_samples,coded_bits_per_symbol,air_bits,"
    "info_bits,capacity_bytes,data_samples,raw_bps,block_bps,session_rate,pad,compact\n";

// Each row repeats the whole key-down span. Only per-member block quantities
// add. raw_bps uses all carriers. block_bps prices info_bits (header and
// padding included) in DATA symbols with pilots and rounding, excluding
// training. rate is the member's coding, session_rate the connected profile.
// compact distinguishes the session header from a full addressed frame.
// capacity_bytes excludes overhead and is zero for an addressed-away pad.
// None of these quantities counts receipts or measures compression.
inline void writeV1Rows(std::ostream& out, char station, std::span<const KeyLevel> levels,
                        std::span<const V1Data> rows, SampleTime cutoff) {
    for (const auto& row : rows) {
        if (row.key_down >= levels.size()) throw std::runtime_error("missing v1 DATA key-down");
        const auto& key = levels[static_cast<std::size_t>(row.key_down)];
        const bool complete = key.frame_end >= 0 && key.frame_end <= cutoff;
        out << station << ',' << row.key_down << ',' << key.queued << ',' << key.count << ','
            << key.frame_start << ',' << key.frame_end << ',' << complete << ',' << row.member
            << ',' << row.members << ',' << row.seq << ',' << row.waveform << ',' << row.modulation
            << ',' << row.rate << ',' << row.codewords << ',' << row.symbol_samples << ','
            << row.coded_bits_per_symbol << ',' << row.air_bits << ',' << row.info_bits << ','
            << row.capacity_bytes << ',' << row.data_samples << ',' << row.raw_bps << ','
            << row.block_bps << ',' << row.session_rate << ',' << row.pad << ',' << row.compact
            << '\n';
    }
}

}  // namespace ultra::parity
