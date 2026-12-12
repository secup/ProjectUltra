#pragma once

#include "ultra/papr_reduction.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cstdint>
#include <chrono>
#include <string>
#include <vector>
#include <functional>
#include <future>

namespace ultra {
namespace gui {

enum class GuiPttMode {
    None = 0,
    SerialRTS = 1,
    SerialDTR = 2,
    Cat = 3,
    HamlibBuiltin = 4
};

// Settings that persist across sessions
struct AppSettings {
    AppSettings();

    // Save/load to file
    bool save(const std::string& path = "") const;
    bool load(const std::string& path = "");

    // Get default settings file path
    static std::string getDefaultPath();

    // Station Info
    char callsign[16] = "N0CALL";  // Standard placeholder callsign
    char grid_square[8] = "";      // Maidenhead locator
    char name[32] = "";
    // Ask before accepting calls: an incoming call waits for the operator's Accept / Reject
    // instead of being answered at once (the protocol's auto-accept off).
    bool ask_before_accepting_calls = false;

    // Radio/PTT settings
    char rig_model[32] = "None";
    char rig_port[64] = "";    // Legacy serial-PTT key, migrated to ptt_serial_port
    int rig_baud = 9600;       // Legacy serial-PTT key, migrated to ptt_serial_baud
    bool use_cat_ptt = false;  // Legacy: meant serial DTR/RTS PTT before CAT existed
    int ptt_serial_line = 1;   // Legacy: 0=DTR, 1=RTS
    int ptt_mode = static_cast<int>(GuiPttMode::None);
    char ptt_serial_port[64] = "";
    int ptt_serial_baud = 9600;
    bool ptt_invert = false;   // Invert line polarity
    char ptt_cat_host[128] = "127.0.0.1";
    int ptt_cat_port = 4532;
    int ptt_hamlib_model_id = 1;
    char ptt_hamlib_model[96] = "Dummy";
    char ptt_hamlib_port[128] = "";
    int ptt_hamlib_baud = 9600;
    int ptt_hamlib_method = 1;  // 0=VOX, 1=CAT, 2=DTR, 3=RTS
    // The radio's VOX delay when it keys on our audio (rig "None (VOX/external)" or Hamlib VOX):
    // it stays in transmit this long after the audio ends. Announced to the peer, which waits it
    // out before answering (INV-TX-RELEASE-001). Ignored with PTT keying.
    int vox_delay_ms = 0;

    // Audio Settings
    char input_device[128] = "Default";   // Selected input device name
    char output_device[128] = "Default";  // Selected output device name
    int tx_delay_ms = 50;      // Delay before TX after PTT
    int tx_tail_ms = 50;       // Delay after TX before releasing PTT
    float tx_drive = ultra::radio::kHardwareTxDefaultPeakTarget; // TX peak target
    bool papr_reduction_enabled = ultra::phy::kPaprReductionDefaultEnabled;

    // Audio Filter Settings
    bool filter_enabled = false;      // Disabled by default (radio's SSB filter sufficient)
    float filter_center = 1500.0f;    // Center frequency in Hz
    float filter_bandwidth = 2900.0f; // Total bandwidth in Hz (covers 2.8 kHz modem)
    int filter_taps = 101;            // FIR filter taps

    // File Transfer Settings
    char receive_directory[512] = ""; // Empty = use default (Downloads folder)

    // Get the effective receive directory (uses default if empty)
    std::string getReceiveDirectory() const;
    // Monitor mode: save every intercepted file whose CRC32 matches its sender's to
    // <receive directory>/monitor/ as it completes (the Monitor window's checkbox). Off by default:
    // other stations' files are kept only when the operator asks.
    bool monitor_auto_save_files = false;

    // Expert Settings (forced modes for advanced operators)
    // 0xFF = AUTO (let protocol decide), any other value = forced
    uint8_t forced_waveform = 0xFF;     // WaveformMode enum
    uint8_t forced_modulation = 0xFF;   // Modulation enum
    uint8_t forced_code_rate = 0xFF;    // CodeRate enum

    // Get platform-specific Downloads folder
    static std::string getDefaultDownloadsPath();
};

class SettingsWindow {
public:
    SettingsWindow();

    // Audio device lists (set by App before rendering)
    std::vector<std::string> input_devices;
    std::vector<std::string> output_devices;

    // Show the settings window (call from main render loop)
    // Returns true if settings were changed
    bool render(AppSettings& settings);

    // Open the window
    void open() { visible_ = true; }
    bool isVisible() const { return visible_; }

    // Callback when callsign changes
    using CallsignChangedCallback = std::function<void(const std::string&)>;
    void setCallsignChangedCallback(CallsignChangedCallback cb) { on_callsign_changed_ = cb; }

    // Callback to reset/rescan audio devices
    using AudioResetCallback = std::function<void()>;
    void setAudioResetCallback(AudioResetCallback cb) { on_audio_reset_ = cb; }

    // Callback when settings window closes (to apply audio changes)
    using ClosedCallback = std::function<void()>;
    void setClosedCallback(ClosedCallback cb) { on_closed_ = cb; }

    // Callback when filter settings change
    using FilterChangedCallback = std::function<void(bool enabled, float center, float bw, int taps)>;
    void setFilterChangedCallback(FilterChangedCallback cb) { on_filter_changed_ = cb; }

    using AskBeforeAcceptChangedCallback = std::function<void(bool ask)>;
    void setAskBeforeAcceptChangedCallback(AskBeforeAcceptChangedCallback cb) {
        on_ask_before_accept_changed_ = cb;
    }

    using PaprReductionChangedCallback = std::function<void(bool enabled)>;
    void setPaprReductionChangedCallback(PaprReductionChangedCallback cb) {
        on_papr_reduction_changed_ = cb;
    }

    // Callback when receive directory changes
    using ReceiveDirChangedCallback = std::function<void(const std::string&)>;
    void setReceiveDirChangedCallback(ReceiveDirChangedCallback cb) { on_receive_dir_changed_ = cb; }

    // Callback when expert settings change (forced waveform/modulation/code rate)
    using ExpertSettingsChangedCallback = std::function<void(uint8_t waveform, uint8_t modulation, uint8_t code_rate)>;
    void setExpertSettingsChangedCallback(ExpertSettingsChangedCallback cb) { on_expert_settings_changed_ = cb; }

    // Callback for the Radio tab "Test PTT" button. Returns empty string on
    // success or an operator-facing error on failure.
    using PttTestCallback = std::function<std::string(const AppSettings&)>;
    void setPttTestCallback(PttTestCallback cb) { on_ptt_test_ = cb; }

    using CatTestCallback = std::function<std::string(const AppSettings&)>;
    void setCatTestCallback(CatTestCallback cb) { on_cat_test_ = cb; }

private:
    bool visible_ = false;
    bool was_visible_ = false;  // Track previous frame visibility

    CallsignChangedCallback on_callsign_changed_;
    AudioResetCallback on_audio_reset_;
    ClosedCallback on_closed_;
    FilterChangedCallback on_filter_changed_;
    AskBeforeAcceptChangedCallback on_ask_before_accept_changed_;
    PaprReductionChangedCallback on_papr_reduction_changed_;
    ReceiveDirChangedCallback on_receive_dir_changed_;
    ExpertSettingsChangedCallback on_expert_settings_changed_;
    PttTestCallback on_ptt_test_;
    CatTestCallback on_cat_test_;

    std::future<std::string> ptt_test_future_;
    std::chrono::steady_clock::time_point ptt_test_deadline_{};
    bool ptt_test_timed_out_ = false;
    std::string ptt_test_status_;
    std::future<std::string> cat_test_future_;
    std::chrono::steady_clock::time_point cat_test_deadline_{};
    bool cat_test_timed_out_ = false;
    std::string cat_test_status_;

    void renderStationTab(AppSettings& settings);
    void renderRadioTab(AppSettings& settings);
    void renderAudioTab(AppSettings& settings);
    void renderExpertTab(AppSettings& settings);
};

} // namespace gui
} // namespace ultra
