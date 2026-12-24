#pragma once

// Only fixed-width fields, opaque handles and borrowed buffers cross the library
// boundary. Keep both generations' modem types and C++ symbols in their own binaries.
// The driver owns a private receive directory and retains the radio until destroy.
#include <cstddef>
#include <cstdint>

#if defined(_WIN32)
#if defined(ULTRA_V1_BUILD)
#define ULTRA_V1_API __declspec(dllexport)
#else
#define ULTRA_V1_API __declspec(dllimport)
#endif
#else
#define ULTRA_V1_API __attribute__((visibility("default")))
#endif

struct V1Station;

struct V1Radio {
    void* context;
    // Copy the whole key-down before returning. Nonzero means queued.
    int (*queue)(void*, const float*, std::size_t) noexcept;
    int (*active)(void*) noexcept;
};

struct V1Config {
    const char* local;
    const char* peer;
    const char* receive_dir;
    V1Radio radio;
    // The operator chose 500 Hz before calling. An answerer needs no choice. It
    // follows the chirp it hears.
    int call_narrow;
};

// Sample zero is the common origin before connect. A negative stamp is absent.
// Receiver completion alone is insufficient. Compare the returned bytes to the
// original and require both endpoint verdicts before crediting any goodput.
struct V1Report {
    std::int64_t samples = 0;
    std::int64_t connected = -1;
    std::int64_t disconnected = -1;
    std::int64_t confirmed = -1;
    std::int64_t received = -1;
    std::int64_t failed = -1;
    std::uint32_t confirmations = 0;
    std::uint32_t receipts = 0;
};

// One DATA member of an accepted key-down. The labels are borrowed
// literals in the adapter. No frame contents leave the station.
struct V1Data {
    std::uint64_t key_down;
    std::uint64_t member;
    std::uint64_t members;
    std::uint16_t seq;
    const char* waveform;
    const char* modulation;
    const char* rate;
    std::uint32_t codewords;
    std::uint64_t symbol_samples;
    std::uint64_t coded_bits_per_symbol;
    std::uint64_t air_bits;
    std::uint64_t info_bits;
    std::uint64_t capacity_bytes;
    std::uint64_t data_samples;
    double raw_bps;
    double block_bps;
    const char* session_rate;
    std::uint32_t pad;
    std::uint32_t compact;
};

extern "C" {
ULTRA_V1_API V1Station* pu_v1_create(const V1Config* config) noexcept;
ULTRA_V1_API void pu_v1_destroy(V1Station* station) noexcept;
// One application submission per fresh station pair. File and message data
// are prepared before dialing, then submitted after the connected callback.
ULTRA_V1_API int pu_v1_dial_file(V1Station* station, const char* path) noexcept;
ULTRA_V1_API int pu_v1_dial_message(V1Station* station, const char* text) noexcept;
// Return zero on harness failure. A radio failure belongs in the report.
ULTRA_V1_API int pu_v1_period(V1Station* station, const float* capture, std::size_t count,
                              V1Report* report) noexcept;
// The pointer is borrowed until the next period or destroy. A file result
// gives the actual receiver path. A message result gives its exact bytes.
ULTRA_V1_API const char* pu_v1_result(const V1Station* station, std::size_t* bytes,
                                      int* is_file) noexcept;
// Read after the last period. key_count checks the join to the card's queue.
ULTRA_V1_API int pu_v1_data(const V1Station* station, std::size_t key_count, const V1Data** data,
                            std::size_t* count) noexcept;
}
