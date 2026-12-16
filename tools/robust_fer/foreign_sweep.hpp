#pragma once

// Question 1 of docs/study/short_call. A blank traffic kind means noise alone.

#include <cstdint>
#include <iosfwd>
#include <optional>
#include <span>
#include <string>

#include "robust_fer/foreign.hpp"
#include "robust_fer/traffic.hpp"

namespace ultra::robustfer {

struct ForeignPlan {
    std::optional<ForeignKind> kind;
    std::string name;
    std::string cell;
    std::string outcomes;
    std::string margins;
    std::uint64_t first;
    std::uint64_t frames;
    std::uint64_t jobs;
};

struct ForeignResult {
    std::optional<Opportunity> sent;
    StationReply reply;
};

inline constexpr auto kForeignHeader =
    "run_id,cell,seed,kind,type,channel,snr_db,mode,station_hash,deaf_class,answer_bits,"
    "wanted_snr_db,foreign_tx,chirps,candidates,decode_reads,decode_rereads,wrong_accepts,"
    "keyed,raw_keyed,wanted_missed,noise_s,min_margin,signature_readings";
inline constexpr auto kMarginHeader = "run_id,cell,seed,index,role,margin";

struct ForeignTables {
    std::ostream& out;
    std::ostream& margins;
    std::string run;

    void write(const ForeignPlan& plan, std::uint64_t seed, const ForeignResult& result) const;
};

const char* noiseChannel(std::uint64_t seed);
void checkForeignSweep();
int foreignSweep(std::span<const std::string> args);

}  // namespace ultra::robustfer
