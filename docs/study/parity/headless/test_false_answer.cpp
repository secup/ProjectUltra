// A v1 caller can take noise for its call's tone answer and enter whatever session the false word
// names. Whatever that is, the station's transmissions are accounted for and the call runs on.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

#include "v1_adapter.cpp"
#include "wire/connect_ack_tone.hpp"

namespace {

namespace fs = std::filesystem;
namespace wire = ultra::protocol::v2;
constexpr std::int64_t kHz = 48000;
constexpr std::size_t kPeriod = 480;

struct Key {
    std::int64_t queued, start, end;
    std::uint64_t samples;
};

// A radio that plays each key-down whole, one after the other.
struct Radio {
    std::int64_t now = 0;
    std::vector<Key> keys;
    static int queue(void* self, const float*, std::size_t count) noexcept {
        auto& r = *static_cast<Radio*>(self);
        if (count == 0) return 0;
        const std::int64_t start = r.keys.empty() ? r.now : std::max(r.now, r.keys.back().end);
        r.keys.push_back({r.now, start, start + static_cast<std::int64_t>(count), count});
        return 1;
    }
    static int active(void* self) noexcept {
        const auto& r = *static_cast<const Radio*>(self);
        return !r.keys.empty() && r.now < r.keys.back().end + kHz / 10 ? 1 : 0;
    }
};

// Every key-down counts as played: a call cut short here is no record of a verdict.
void save(const fs::path& folder, const Radio& radio, const V1Ledger& ledger) {
    std::ofstream levels(folder / "levels.csv");
    levels << "station,queued,samples,raw_peak,gain,played\n";
    for (const Key& key : radio.keys)
        levels << "A," << key.queued << ',' << key.samples << ",0.5,1,1\n";
    std::ofstream out(folder / "v1_data.csv");
    out << std::setprecision(17)
        << "station,key_down,queued,samples,frame_start,frame_end,completed,member,members,seq,"
           "waveform,modulation,rate,codewords,symbol_samples,coded_bits_per_symbol,air_bits,"
           "info_bits,capacity_bytes,data_samples,raw_bps,block_bps,session_rate,pad,compact\n";
    for (const V1Data& row : ledger.rows) {
        const Key& key = radio.keys[row.key_down];
        out << "A," << row.key_down << ',' << key.queued << ',' << key.samples << ',' << key.start
            << ',' << key.end << ',' << 1 << ',' << row.member << ',' << row.members << ','
            << row.seq << ',' << row.waveform << ',' << row.modulation << ',' << row.rate << ','
            << row.codewords << ',' << row.symbol_samples << ',' << row.coded_bits_per_symbol << ','
            << row.air_bits << ',' << row.info_bits << ',' << row.capacity_bytes << ','
            << row.data_samples << ',' << row.raw_bps << ',' << row.block_bps << ','
            << row.session_rate << ',' << row.pad << ',' << row.compact << '\n';
    }
}

// The call to its end or `seconds`; false when the harness, not v1, would stop it.
bool call(std::uint32_t word, bool file, const fs::path& folder, int seconds) {
    const auto ack = wire::unpackConnectAckWord(word);
    fs::create_directories(folder / "rx");
    const std::string rx = (folder / "rx").string();
    Radio radio;
    const V1Config config{"VE2ABC", "W1AW", rx.c_str(), {&radio, Radio::queue, Radio::active}, 1};
    V1Station station(config);
    std::string item = "a message to nobody, forty bytes of text";
    if (file) {
        const fs::path path = folder / "item.bin";
        std::ofstream(path, std::ios::binary) << std::string(1000, 'x') << word;
        item = path.string();
    }
    if (!station.dial(item.c_str(), file)) return false;
    const std::vector<float> silence(kPeriod);
    bool heard = false;
    bool good = true;
    const std::int64_t limit = seconds * kHz;
    while (radio.now < limit && good) {
        radio.now += kPeriod;
        good = station.advance(silence.data(), silence.size());
        if (!heard && !Radio::active(&radio) && station.protocol.connectAckToneExpected()) {
            heard = true;
            ultra::waveform::tone_burst_ack::ToneBurstAckDetection d{};
            d.payload = wire::connectAckTonePayload(word);
            d.symbol_ms_used = 25;
            if (!station.protocol.isToneBurstAckCandidatePlausible(d.payload)) return false;
            station.modem.noteConnectAckToneHeard(0.0F, d.symbol_ms_used);
            station.protocol.onToneBurstAck(d);
        }
        if (station.report.failed >= 0 && !Radio::active(&radio)) break;
    }
    save(folder, radio, station.ledger);
    std::printf("%s,%s,%s,%d,%s,%s,keys %zu,rows %zu,up %.1f,end %.1f\n",
                ultra::protocol::waveformModeToString(ack->waveform),
                ultra::modulationToString(ack->modulation), ultra::codeRateToString(ack->code_rate),
                ack->cw_count, file ? "file" : "message", good ? "ok" : "REFUSED",
                radio.keys.size(), station.ledger.rows.size(),
                static_cast<double>(station.report.connected) / kHz,
                static_cast<double>(radio.now) / kHz);
    std::fflush(stdout);
    return good && heard && station.report.connected >= 0;
}

}  // namespace

// test_false_answer FOLDER SHARD SHARDS SECONDS CODEWORDS: the frame size named, 0 for all 16.
// check_false_answer.py reads what the calls leave in FOLDER.
int main(int argc, char** argv) {
    if (argc != 6) return 2;
    ultra::setLogLevel(ultra::LogLevel::NONE);
    const fs::path root = argv[1];
    const unsigned shard = std::strtoul(argv[2], nullptr, 10);
    const unsigned shards = std::strtoul(argv[3], nullptr, 10);
    const int codewords = std::atoi(argv[5]);
    unsigned index = 0;
    int bad = 0;
    std::vector<std::uint32_t> seen;
    // Waveform to rung, bits 0-15. Two words that differ only in an MC-DPSK rung name one profile.
    for (std::uint32_t word = 0; word < (1U << 16U); ++word) {
        const auto ack = wire::unpackConnectAckWord(word);
        if (!ack || (codewords != 0 && ack->cw_count != codewords)) continue;
        const std::uint32_t profile = word & 0x1FFFU;
        if (std::find(seen.begin(), seen.end(), profile) != seen.end()) continue;
        seen.push_back(profile);
        for (const bool file : {false, true}) {
            if (index++ % shards != shard) continue;
            const fs::path folder = root / (std::to_string(word) + (file ? "f" : "m"));
            if (!call(word, file, folder, std::atoi(argv[4]))) ++bad;
        }
    }
    std::printf("shard %u: %d bad of %u calls\n", shard, bad, index);
    return bad == 0 ? 0 : 1;
}
