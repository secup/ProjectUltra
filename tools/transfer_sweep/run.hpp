#pragma once

// One file transfer between two whole stations over the simulated air (docs/design/tools.md,
// transfer_sweep): A has a file queued and calls B; the run ends once both ends have their
// transfer's verdict, when A's call fails, or at the timeout.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "engine/station_core.hpp"
#include "sim/level_profile.hpp"
#include "sim/path.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

struct TransferCell {
    double snr_db = -10.0;                     // each sender's PEP over the other's noise, 3 kHz
    std::optional<sim::FadingProfile> fading;  // none: AWGN
    Radios radios;
    std::size_t file_bytes = 1024;
    double timeout_s = 1800.0;
    RungCode first_rung{1};
    sim::LevelProfile level{};         // Common to both directions on the air clock.
    std::optional<double> rx_gain_db;  // Both receivers, after noise. Omitted uses unity.
};

struct TransferResult {
    std::array<std::uint64_t, 2> clipped_samples{};  // A then B, before the cards resample.
    double elapsed_s = 0.0;  // call start through both verdicts, or the timeout
    // The only success: B took a file equal to A's, A had it acknowledged (FileSent), and neither
    // end reported TransferFailed, by the timeout.
    bool delivered = false;
    bool a_sent = false;
    bool b_received = false;
    bool a_failed = false;       // TransferFailed or CallFailed at A
    bool a_call_failed = false;  // CallFailed: the handshake never connected
    bool b_failed = false;       // TransferFailed at B: its file never completed
    bool file_taken = false;     // takeFile succeeded, independently of B's event
    bool file_matches = false;   // what B took equals what A queued
    // On the air, in seconds from the call: A's Connected, B's FileReceived, A's FileSent.
    double connected_s = 0.0;
    double received_s = 0.0;
    double sent_s = 0.0;
    // Why each end's transfer failed (its first TransferFailed's transfer_end; None: it did not,
    // or the call failed), when, and when it last heard its peer: A an answered ACK, B a decoded
    // frame. -1: never.
    engine::TransferEnd a_end = engine::TransferEnd::None;
    engine::TransferEnd b_end = engine::TransferEnd::None;
    double a_failed_s = -1.0;
    double b_failed_s = -1.0;
    double a_last_decoded_s = -1.0;
    double b_last_decoded_s = -1.0;
    double a_last_answered_s = -1.0;
    // A's ACK windows (AckHeard): all, with a word decoded, answered; set too late to search (a
    // fault); A's key-downs since its last answered ACK; and the starts of decoded words that
    // answered nothing (a fault of the call's logic, not the channel).
    int a_ack_windows = 0;
    int a_ack_decoded = 0;
    int a_ack_answered = 0;
    int a_ack_late = 0;
    int a_keydowns_since_answered = 0;
    std::vector<double> a_unanswered_s;
    int a_keydowns = 0;  // A's key-downs: CONNECTs, bursts, its Disconnect
    int b_keydowns = 0;  // B's: CONNECT_ACKs and ACKs
    // The frames B found and decoded, by modulation: 16-FSK and DQPSK carry data (16-FSK the ACKs'
    // tones too, at A), DBPSK control.
    int b_fsk_found = 0;
    int b_fsk_decoded = 0;
    int b_dqpsk_found = 0;
    int b_dqpsk_decoded = 0;
    int b_dbpsk_found = 0;
    int b_dbpsk_decoded = 0;
};

// The file's bits over A's Connected to its FileSent: the sender's whole transfer, every resend
// and turnaround in it (v1's gate reported the same span). 0 unless delivered.
double goodputBps(const TransferResult& result, std::size_t file_bytes);

TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed, CallLog* log = nullptr);

}  // namespace ultra::sweep
