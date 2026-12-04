#pragma once

#include "ultra/dsp.hpp"
#include "imgui.h"
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

namespace ultra {
namespace gui {

// Color palette for waterfall
struct WaterfallPalette {
    static constexpr int NUM_COLORS = 256;
    uint32_t colors[NUM_COLORS];  // ABGR format for OpenGL

    static WaterfallPalette createDefault();
};

class WaterfallWidget {
public:
    WaterfallWidget();
    ~WaterfallWidget();

    // Configuration
    void setFFTSize(int size);  // Power of 2, default 2048
    void setHistoryDepth(int lines);  // Number of history lines, default 200
    void setSampleRate(float rate);
    void setFrequencyRange(float min_hz, float max_hz);
    void setDynamicRange(float min_db, float max_db);
    void setRadioFrequency(std::optional<int64_t> frequency_hz, bool stale);

    // Feed audio samples (called from audio thread or main thread)
    void addSamples(const float* samples, size_t count);

    // Render the waterfall (call from render loop)
    void render();

    // Get current settings
    float getMinFreq() const { return min_freq_; }
    float getMaxFreq() const { return max_freq_; }
    float getMinDB() const { return min_db_; }
    float getMaxDB() const { return max_db_; }

private:
    // FFT processing
    void processFFT();
    void updateTexture();

    // OpenGL texture management
    void createTexture();
    void destroyTexture();

    // FFT
    std::unique_ptr<FFT> fft_;
    int fft_size_ = 0;  // Start at 0 so first setFFTSize() initializes

    // Input buffer
    std::vector<float> input_buffer_;
    std::mutex input_mutex_;

    // Spectrum history (each row is one FFT result)
    std::vector<uint32_t> waterfall_data_;  // ABGR pixels
    int history_depth_ = 200;
    int current_line_ = 0;

    // Wall-clock row pacing. Audio is delivered in bursts (one soundcard
    // period — ~170 ms — at a time), but the waterfall should scroll at a
    // steady ~sample_rate/hop rows per second. We emit rows metered by
    // elapsed wall time and let input_buffer_ act as a small jitter buffer;
    // a large backlog (a whole TX burst dumped at once, or recovery from a
    // render stall) is drained fast so TX still appears promptly.
    std::chrono::steady_clock::time_point last_fft_time_{};
    bool fft_clock_started_ = false;
    double row_credit_ = 0.0;

    // Display parameters
    float sample_rate_ = 48000.0f;
    float min_freq_ = 0.0f;
    float max_freq_ = 3000.0f;
    float min_db_ = -80.0f;
    float max_db_ = 0.0f;
    std::optional<int64_t> radio_frequency_hz_;
    bool radio_frequency_stale_ = false;

    // Color palette
    WaterfallPalette palette_;

    // OpenGL texture
    unsigned int texture_id_ = 0;
    int texture_width_ = 0;
    int texture_height_ = 0;
    bool texture_dirty_ = false;

    // Window function
    std::vector<float> window_;
    void createWindow();

    // Frequency bin mapping
    int freqToBin(float freq) const;
    int getDisplayBins() const;
};

} // namespace gui
} // namespace ultra
