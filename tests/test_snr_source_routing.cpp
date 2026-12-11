#include "gui/modem/modem_types.hpp"
#include "gui/modem/streaming_decoder.hpp"

#include <iostream>
#include <stdexcept>
#include <string>

using ultra::SNRSource;
using ultra::gui::DecodeResult;
using ultra::gui::LoopbackStats;

namespace {

void check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

LoopbackStats statsFromDecode(const DecodeResult& result) {
    LoopbackStats stats;
    stats.snr_db = result.snr_db;
    stats.snr_source = result.snr_source;
    stats.has_idle_in_band_snr_db = result.has_idle_in_band_snr_db;
    stats.idle_in_band_snr_db = result.idle_in_band_snr_db;
    stats.has_ofdm_broadband_snr_db = result.has_ofdm_broadband_snr_db;
    stats.ofdm_broadband_snr_db = result.ofdm_broadband_snr_db;
    stats.ofdm_internal_snr_db = result.ofdm_internal_snr_db;
    stats.sync_quality_db = result.sync_quality_db;
    return stats;
}

void connectedOFDMKeepsBroadbandSourceForConsumers() {
    DecodeResult result;
    result.snr_db = 15.4f;
    result.snr_source = SNRSource::OFDM_BROADBAND;
    result.has_idle_in_band_snr_db = true;
    result.idle_in_band_snr_db = -0.7f;
    result.has_ofdm_broadband_snr_db = true;
    result.ofdm_broadband_snr_db = 15.4f;
    result.ofdm_internal_snr_db = 24.3f;
    result.sync_quality_db = 27.4f;

    const LoopbackStats stats = statsFromDecode(result);
    check(stats.snr_db == 15.4f, "consumer SNR value changed");
    check(stats.snr_source == SNRSource::OFDM_BROADBAND,
          "connected OFDM data must route OFDM broadband source");
    check(stats.has_idle_in_band_snr_db && stats.idle_in_band_snr_db == -0.7f,
          "the idle in-band value rides beside the routed one, not instead of it");
}

} // namespace

int main() {
    try {
        connectedOFDMKeepsBroadbandSourceForConsumers();
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << "\n";
        return 1;
    }

    std::cout << "SNR source routing tests passed\n";
    return 0;
}
