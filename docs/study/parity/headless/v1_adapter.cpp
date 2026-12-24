// Frozen v1's production station, driven synchronously by the comparison card.
// The driver supplies the same capture, keying and air clock as the v2 harness.
#include "v1_adapter.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "protocol/connection.hpp"
#include "protocol/protocol_engine.hpp"
#include "ultra/logging.hpp"
#include "v1_ledger.hpp"

namespace {

using Connection = ultra::protocol::Connection;
using State = ultra::protocol::ConnectionState;

void stamp(std::int64_t& at, const V1Report& report) {
    if (at < 0) at = report.samples;
}

bool present(const char* value) {
    return value != nullptr && *value != '\0';
}

}  // namespace

struct V1Station {
    V1Radio radio;
    V1Ledger ledger;
    std::string peer;
    V1Report report;
    std::string payload;
    std::string result;
    bool file = false;
    bool got_file = false;
    bool submitted = false;
    bool on_wire = false;
    bool malfunction = false;

    // Destroy the shared core first. Its destructor stops receiver delivery
    // and uninstalls callbacks before either engine disappears.
    ultra::gui::ModemEngine modem;
    ultra::protocol::ProtocolEngine protocol;
    ultra::gui::StationCore core{modem, protocol};

    explicit V1Station(const V1Config& config) : radio(config.radio), peer(config.peer) {
        modem.setSynchronousMode(true);
        modem.setLocalCallsign(config.local);
        protocol.setLocalCallsign(config.local);
        // v1 GUI startup links the protocol's soft-combining buffer to the
        // demodulator. StationCore alone does not make this connection.
        protocol.setSoftCombiningHARQ(true);
        modem.setSoftCombineBuffer(protocol.softCombineBuffer());
        protocol.setReceiveDirectory(config.receive_dir);
        // What the GUI's Bandwidth selector and the TNC's BW500 both set, and all they set.
        if (config.call_narrow) {
            protocol.setPreferredMode(ultra::protocol::WaveformMode::OFDM_NARROW);
            modem.setNarrowbandControl(true);
        }
        ultra::gui::StationFrontend front;
        front.queue_tx = [this](const auto& audio, const char* context, bool data, bool) {
            const bool ok = ledger.queue(radio, modem, audio, context, data);
            if (!ok) malfunction = true;
            return ok;
        };
        front.tx_active = [this] { return radio.active(radio.context) != 0; };
        front.on_connection_changed = [this](State state, const std::string& who, bool) {
            if (state == State::CONNECTED) {
                // This observer runs under the protocol lock. The role is published atomically.
                const int initiator = payload.empty() ? 0 : 1;
                if (report.connected >= 0 || who != peer ||
                    protocol.connectedAsInitiator() != initiator)
                    malfunction = true;
                stamp(report.connected, report);
            }
            if (state == State::DISCONNECTED) {
                stamp(report.disconnected, report);
                if (report.connected < 0 && !payload.empty()) stamp(report.failed, report);
            }
        };
        core.install(std::move(front));
        observe();
        core.tick();  // establish the initial tick at sample zero
    }

    void observe() {
        protocol.setFileReceivedCallback(
            [this](const std::string& path, bool ok, const std::string&) {
                if (ok)
                    receive(path, true);
                else
                    stamp(report.failed, report);
            });
        protocol.setFileSentCallback([this](bool ok, const std::string&) { confirm(ok, true); });
        protocol.setMessageReceivedCallback(
            [this](const std::string& from, const std::string& text) {
                if (from != peer) malfunction = true;
                receive(text, false);
            });
        protocol.setMessageTxStatusCallback([this](const Connection::MessageTxStatusEvent& e) {
            if (e.binary || e.remote_call != peer || e.text != payload) malfunction = true;
            if (e.status == Connection::MessageTxStatus::SUBMITTED) {
                if (!submitted || on_wire || !e.sequence_valid) malfunction = true;
                on_wire = true;
            } else {
                const bool delivered = e.status == Connection::MessageTxStatus::DELIVERED;
                if (delivered && (!on_wire || !e.sequence_valid)) malfunction = true;
                confirm(delivered, false);
            }
        });
    }

    void receive(const std::string& value, bool is_file) {
        if (++report.receipts == 1) {
            result = value;
            got_file = is_file;
            stamp(report.received, report);
        }
    }

    void confirm(bool ok, bool is_file) {
        if (!submitted || file != is_file) malfunction = true;
        if (ok) {
            ++report.confirmations;
            stamp(report.confirmed, report);
        } else {
            stamp(report.failed, report);
        }
    }

    bool dial(const char* item, bool is_file) {
        if (!present(item) || !payload.empty() || report.samples != 0) return false;
        payload = item;
        file = is_file;
        return protocol.connect(peer) && !malfunction;
    }

    bool advance(const float* capture, std::size_t count) {
        const auto left = std::numeric_limits<std::int64_t>::max() - report.samples;
        if (count == 0 || count > static_cast<std::uint64_t>(left)) return false;
        report.samples += static_cast<std::int64_t>(count);
        modem.feedAudio(capture, count);
        if (modem.clock().samples() != static_cast<std::uint64_t>(report.samples)) return false;
        modem.processRxBuffer();
        // The connection observer can run under the protocol mutex. Do not
        // submit inside that callback. Like v1's scripted GUI, submit after
        // processing input and before ticking the connection timers.
        if (!submitted && !payload.empty() && report.connected >= 0 && report.failed < 0 &&
            report.disconnected < 0) {
            submitted = true;
            if (!(file ? protocol.sendFile(payload) : protocol.sendMessage(payload))) return false;
        }
        core.tick();
        return !malfunction;
    }
};

V1Station* pu_v1_create(const V1Config* config) noexcept {
    if (!config || !present(config->local) || !present(config->peer) ||
        !present(config->receive_dir) || !config->radio.queue || !config->radio.active)
        return nullptr;
    try {
        static const bool quiet = [] {
            ultra::setLogLevel(ultra::LogLevel::NONE);
            return true;
        }();
        (void)quiet;
        return new V1Station(*config);
    } catch (...) {
        return nullptr;
    }
}

void pu_v1_destroy(V1Station* station) noexcept {
    delete station;
}

int pu_v1_dial_file(V1Station* station, const char* path) noexcept {
    try {
        return station && station->dial(path, true);
    } catch (...) {
        return 0;
    }
}

int pu_v1_dial_message(V1Station* station, const char* text) noexcept {
    try {
        return station && station->dial(text, false);
    } catch (...) {
        return 0;
    }
}

int pu_v1_period(V1Station* station, const float* capture, std::size_t count,
                 V1Report* report) noexcept {
    try {
        if (!station || !capture || !report || !station->advance(capture, count)) return 0;
        *report = station->report;
        return 1;
    } catch (...) {
        return 0;
    }
}

const char* pu_v1_result(const V1Station* station, std::size_t* bytes, int* is_file) noexcept {
    if (!station || !bytes || !is_file || station->report.receipts != 1) return nullptr;
    *bytes = station->result.size();
    *is_file = station->got_file ? 1 : 0;
    return station->result.c_str();
}

int pu_v1_data(const V1Station* station, std::size_t key_count, const V1Data** data,
               std::size_t* count) noexcept {
    if (!station || !data || !count || station->ledger.keys != key_count) return 0;
    *data = station->ledger.rows.data();
    *count = station->ledger.rows.size();
    return 1;
}
