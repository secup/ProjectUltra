// Audit 2026-12-08 (threading, suspected): the session-end reset (ModemEngine::setConnected and the
// decoder resets it runs) is called on whatever thread ends the session - the decode thread for a
// received frame, the protocol tick on the main loop, the GUI's render thread - while the feeding
// thread may be inside ModemEngine::feedAudio. StreamingDecoder::feedAudio feeds the tone-ACK
// monitor before its ring-buffer lock ("no mutex needed", one feeder assumed); the engine's
// rx_decode_mutex_ was declared and never used (deleted 2026-12-11). Nothing visible orders a reset
// against a feed. This test runs both on two
// threads: one feeds real CONNECTs in 20 ms chunks (the decoders work on them), the other flips the
// connected state. Run it under a sanitizer (-fsanitize=thread; /fsanitize=address on MSVC) for a
// deterministic report; a plain build may crash. It checks that feeding still decodes afterwards.

#include "gui/modem/modem_engine.hpp"
#include "protocol/connect_ack_tone.hpp"
#include "protocol/frame_v2.hpp"

#include <atomic>
#include <bitset>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <random>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;

namespace {
// Counts the CONNECTs an engine delivers (the frame that opens a call).
void countConnects(ModemEngine& m, std::atomic<int>& heard) {
    m.setRawDataCallback([&heard](const Bytes& data) {
        if (data.size() >= 3 &&
            static_cast<protocol::v2::FrameType>(data[2]) == protocol::v2::FrameType::CONNECT) {
            heard.fetch_add(1);
        }
    });
}
}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    // "waveform": the receiver in a connected OFDM session decoding real OFDM DATA frames while a
    // thread of its own cycles the waveform (MC-DPSK / OFDM_CHIRP / OFDM_NARROW) and the session
    // (setConnected) - the waveform swap is the riskiest path, and CONNECTs never reach OFDM decode.
    // ULTRA_RESET_FEED_MODE: "sync" - the control: synchronous decode, resets on the feeding thread
    // between feeds (nothing concurrent; must never fail); "decode" - the engine's own decode thread,
    // resets on the feeding thread (reset vs decode); default - resets on a thread of their own
    // (reset vs feed and decode).
    const char* mode_env = std::getenv("ULTRA_RESET_FEED_MODE");
    const std::string mode = mode_env ? mode_env : "thread";
    const bool same_thread = mode != "thread";
    constexpr size_t kFs = 48000;
    constexpr size_t kChunk = kFs / 50;

    // A caller's CONNECT and five retries (the first DBPSK, the retries 16-FSK: both decode paths).
    ModemEngine caller;
    caller.setLogPrefix("ALPHA");
    const Bytes call = protocol::v2::ConnectFrame::makeConnect(
                           "ALPHA", "BRAVO",
                           protocol::ModeCapabilities::ALL | protocol::ModeCapabilities::PHY_MASK_V1,
                           static_cast<uint8_t>(protocol::WaveformMode::AUTO))
                           .serialize();
    std::vector<float> air;
    std::mt19937 rng(11);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (int k = 0; k < 6; ++k) {
        air.resize(air.size() + kFs / 2, 0.0f);
        const auto connect = caller.transmit(call);
        air.insert(air.end(), connect.begin(), connect.end());
    }
    for (auto& v : air) v += static_cast<float>(noise(rng));

    if (mode == "waveform") {
        ModemEngine tx;
        tx.setLogPrefix("ALPHA");
        tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        std::vector<float> ofdm(kFs / 2, 0.0f);
        for (int k = 0; k < 24; ++k) {
            const std::string text = "ownership frame " + std::to_string(k);
            const auto frame = tx.transmit(protocol::v2::makeFixedDataFrame(
                                               "ALPHA", "BRAVO", static_cast<uint16_t>(k + 1),
                                               Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                               .serialize());
            ofdm.insert(ofdm.end(), frame.begin(), frame.end());
            ofdm.insert(ofdm.end(), kFs / 4, 0.0f);
        }
        for (auto& v : ofdm) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        std::atomic<bool> done{false};
        std::thread cycler([&] {
            const protocol::WaveformMode modes[] = {protocol::WaveformMode::MC_DPSK,
                                                    protocol::WaveformMode::OFDM_CHIRP,
                                                    protocol::WaveformMode::OFDM_NARROW};
            int k = 0;
            while (!done.load()) {
                rx.setWaveformMode(modes[k % 3]);
                if (k % 4 == 3) rx.setConnected((k / 4) % 2 == 0);
                ++k;
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        });
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t i = 0; i < ofdm.size(); i += kChunk) {
                rx.feedAudio(ofdm.data() + i, std::min(kChunk, ofdm.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        done.store(true);
        cycler.join();
        std::printf("[PASS] OFDM frames decoded while the waveform and session were cycled (no crash)\n");
        return 0;
    }

    if (mode == "rxtime") {
        // The last completed decode's time (ModemEngine::last_rx_complete_time_) is written by the
        // decode threads as they deliver frames and read on the TX path (postProcessTx ->
        // peerTxReleaseRemainingMs: a peer whose VOX still holds its transmitter keyed stretches our
        // lead-in) by whichever thread keys a frame. Here CONNECTs decode on the engine's decode thread
        // while another thread keys frames with a peer release announced. Under TSan the plain
        // time_point reported.
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        rx.setPeerTxReleaseMs(400);
        std::atomic<int> heard{0};
        countConnects(rx, heard);
        std::atomic<bool> done{false};
        std::atomic<int> keyed{0};
        std::thread tx([&] {
            while (!done.load()) {
                const auto a = rx.transmit(protocol::v2::ConnectFrame::makeConnect(
                                               "BRAVO", "ALPHA",
                                               protocol::ModeCapabilities::ALL |
                                                   protocol::ModeCapabilities::PHY_MASK_V1,
                                               static_cast<uint8_t>(protocol::WaveformMode::AUTO))
                                               .serialize());
                if (!a.empty()) keyed.fetch_add(1);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < air.size(); i += kChunk) {
            rx.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            std::this_thread::sleep_until(t0 + std::chrono::microseconds((i + kChunk) * 1000000 / kFs));
        }
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (heard.load() < 6 && std::chrono::steady_clock::now() < until) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        done.store(true);
        tx.join();
        const bool ok = heard.load() > 0 && keyed.load() > 0;
        std::printf("%s %d of 6 CONNECTs heard while %d frames were keyed from another thread\n",
                    ok ? "[PASS]" : "[FAIL]", heard.load(), keyed.load());
        return ok ? 0 : 1;
    }

    if (mode == "connectrx") {
        // The decode thread delivering a handshake frame reads the engine's session state
        // (ModemEngine::connected_: a CONNECT heard while not connected names the call's bandwidth,
        // modem_dual_listen.cpp) while the session thread sets it (setConnected / setHandshakeComplete).
        // Here CONNECTs decode on the engine's decode thread while a thread toggles both. Under TSan
        // the plain bool reported.
        std::vector<float> rx_air(kFs / 2, 0.0f);
        for (int k = 0; k < 4; ++k) {
            ModemEngine c;
            c.setLogPrefix("ALPHA");
            const auto f = c.transmit(protocol::v2::ConnectFrame::makeConnect(
                                          "ALPHA", "BRAVO",
                                          protocol::ModeCapabilities::ALL |
                                              protocol::ModeCapabilities::PHY_MASK_V1,
                                          static_cast<uint8_t>(protocol::WaveformMode::AUTO))
                                          .serialize());
            rx_air.insert(rx_air.end(), f.begin(), f.end());
            rx_air.insert(rx_air.end(), kFs / 2, 0.0f);
        }
        for (auto& v : rx_air) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setLocalCallsign("BRAVO");
        rx.setSynchronousMode(false);
        std::atomic<int> connects{0};
        rx.setRawDataCallback([&](const Bytes& d, bool) {
            if (protocol::v2::parseHeader(d).type == protocol::v2::FrameType::CONNECT) connects.fetch_add(1);
        });
        std::atomic<bool> done{false};
        std::atomic<long long> toggles{0};
        std::thread session([&] {
            // Right after each delivered CONNECT (the decode thread's read), the session state moves
            // (a write no lock orders after that read). Toggling between CONNECTs, not during one: a
            // toggle resets the decoder and would cost the CONNECT in flight.
            int seen = 0;
            while (!done.load()) {
                if (connects.load() > seen) {
                    seen = connects.load();
                    rx.setConnected(true);
                    rx.setHandshakeComplete(true);
                    rx.setHandshakeComplete(false);
                    rx.setConnected(false);
                    toggles.fetch_add(1);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < rx_air.size(); i += kChunk) {
            rx.feedAudio(rx_air.data() + i, std::min(kChunk, rx_air.size() - i));
            std::this_thread::sleep_until(t0 + std::chrono::microseconds((i + kChunk) * 1000000 / kFs));
        }
        done.store(true);
        session.join();
        rx.setConnected(false);
        // A delivered CONNECT is the read under test and a toggle follows it; a toggle's decoder
        // reset may cost the next CONNECT's start, so one delivery and one toggle show the path ran.
        const bool ok = connects.load() > 0 && toggles.load() > 0;
        std::printf("%s %d of 4 CONNECTs delivered while the session state toggled %lld times\n",
                    ok ? "[PASS]" : "[FAIL]", connects.load(), toggles.load());
        return ok ? 0 : 1;
    }

    if (mode == "crossing") {
        // The waveform follow's crossing (ModemEngine::crossConnectedWaveform, from a protocol callback
        // on a decode thread or the tick) writes the data mode and OFDM config the TX plan reads, then
        // switches the waveform; the tick's queued-frame send (ModemEngine::transmit, outside the
        // protocol's mutex) reads them. Every frame transmit returns must be one of the two
        // profiles the session crosses between - never one waveform keyed at the other's
        // constellation.
        ModemEngine m;
        m.setLogPrefix("ALPHA");
        m.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        m.setMcDpskSessionAddresses(protocol::v2::hashCallsign("ALPHA"), protocol::v2::hashCallsign("BRAVO"));
        std::atomic<bool> done{false};
        std::atomic<int> crossings{0};
        std::thread session([&] {
            int k = 0;
            while (!done.load()) {
                if (k++ % 2) {
                    m.crossConnectedWaveform(protocol::WaveformMode::MC_DPSK, Modulation::MFSK16_FAST,
                                             CodeRate::R1_4, 3, 8, 1024);
                } else {
                    m.crossConnectedWaveform(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                             CodeRate::R1_2, 0, 0, 0);
                }
                crossings.fetch_add(1);
                std::this_thread::sleep_for(std::chrono::microseconds(300));
            }
        });
        int sent = 0, foreign = 0;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(20);
        while (std::chrono::steady_clock::now() < until) {
            const auto audio = m.transmit(
                protocol::v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(sent + 1), "x")
                    .serialize());
            if (audio.empty()) continue;
            ++sent;
            const auto plan = m.lastTxPlanForTesting();
            const bool ofdm_ok = plan.first == protocol::WaveformMode::OFDM_CHIRP &&
                                 plan.second == Modulation::QPSK;
            const bool mc_ok = plan.first == protocol::WaveformMode::MC_DPSK &&
                               plan.second == Modulation::MFSK16_FAST;
            if (!ofdm_ok && !mc_ok && foreign++ < 5) {
                std::printf("  frame keyed on %s at %s\n", protocol::waveformModeToString(plan.first),
                            modulationToString(plan.second));
            }
        }
        done.store(true);
        session.join();
        const bool ok = foreign == 0 && sent > 0;
        std::printf("%s %d frames sent across %d crossings, %d on a mixed profile\n",
                    ok ? "[PASS]" : "[FAIL]", sent, crossings.load(), foreign);
        return ok ? 0 : 1;
    }

    if (mode == "groupsize") {
        // BUG-BURST-GROUP-SIZE-CROSS-THREAD: ModemEngine::setDataMode runs on whichever thread changes
        // the session (the feeder in a tone CONNECT_ACK callback, the main loop's tick, a decode
        // thread delivering a frame) and sets the decoder's fallback burst group size, which read the
        // decode thread's descriptor lock and wrote the size it collects groups by. Here the engine's
        // decode thread decodes real descriptor-led OFDM bursts while a session thread re-sets the
        // data mode (in a connected OFDM session each set rebuilds the decoder's waveform, so a burst
        // it lands in is lost - those are the race's window, not its verdict). Then the thread stops
        // and the last bursts must deliver whole groups; under TSan the plain field accesses reported.
        ModemEngine tx;
        tx.setLogPrefix("ALPHA");
        tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        constexpr int kBursts = 5;
        std::vector<float> ofdm(kFs / 2, 0.0f);
        constexpr int kCleanBursts = 2;
        size_t clean_from = 0;
        for (int b = 0; b < kBursts; ++b) {
            if (b == kBursts - kCleanBursts) clean_from = ofdm.size();
            std::vector<Bytes> group;
            for (int k = 0; k < 2; ++k) {
                const std::string text = "group " + std::to_string(b) + " frame " + std::to_string(k);
                group.push_back(protocol::v2::makeFixedDataFrame(
                                    "ALPHA", "BRAVO", static_cast<uint16_t>(b * 2 + k + 1),
                                    Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                    .serialize());
            }
            const auto burst = tx.transmitBurst(group, static_cast<uint16_t>(b + 1));
            ofdm.insert(ofdm.end(), burst.begin(), burst.end());
            ofdm.insert(ofdm.end(), kFs / 2, 0.0f);
        }
        for (auto& v : ofdm) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        // The verdict is the race's effect on the decoder, not the machine's speed: a sanitizer build
        // on a slow runner decodes slower than real time, and the real-time load-shed (stay within
        // 2 s of live) then skipped the last group's start (CI 2026-12-11: "1 of 2 bursts whole").
        rx.setRealTimeAudioForTesting(false);
        // Each burst's group sequence is b + 1; the clean bursts are scored by sequence, so a raced
        // burst a lagging decoder completes after the race ends is never counted as a clean one.
        std::atomic<int> groups{0}, complete{0};
        std::atomic<uint32_t> whole_seqs{0};
        rx.setBurstGroupCallback([&](uint16_t seq, const std::vector<Bytes>&, bool all_ok, float,
                                     uint16_t, uint8_t, bool) {
            groups.fetch_add(1);
            if (all_ok) {
                complete.fetch_add(1);
                if (seq < 32) whole_seqs.fetch_or(1u << seq);
            }
        });
        uint32_t clean_seqs = 0;
        for (int b = kBursts - kCleanBursts; b < kBursts; ++b) clean_seqs |= 1u << (b + 1);
        std::atomic<int> frames{0};
        rx.setRawDataCallback([&](const Bytes&, bool) { frames.fetch_add(1); });
        std::atomic<bool> done{false};
        std::atomic<long long> sets{0};
        std::thread session([&] {
            while (!done.load()) {
                rx.setDataMode(Modulation::QPSK, CodeRate::R1_2);
                sets.fetch_add(1);
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        });
        // Fed in real time, as a sound card does: a decoder slowed by a sanitizer (5-15x) still
        // keeps its backlog far inside the 20 s ring (MAX_PENDING_SAMPLES) instead of losing audio.
        auto feed = [&](size_t from, size_t to) {
            const auto t0 = std::chrono::steady_clock::now();
            for (size_t i = from; i < to; i += kChunk) {
                rx.feedAudio(ofdm.data() + i, std::min(kChunk, to - i));
                std::this_thread::sleep_until(
                    t0 + std::chrono::microseconds((i + kChunk - from) * 1000000 / kFs));
            }
        };
        feed(0, clean_from);
        done.store(true);
        session.join();
        feed(clean_from, ofdm.size());
        // A sound card keeps delivering audio after the last burst: the wait feeds the noise floor
        // in real time. Bounded by work: it returns as soon as both clean groups are in; the ceiling
        // only lengthens a failure (a sanitizer build's decoder can trail the feed by seconds).
        std::vector<float> tail(kChunk);
        size_t tail_fed = 0;
        const auto tail_t0 = std::chrono::steady_clock::now();
        const auto until = tail_t0 + std::chrono::seconds(60);
        while ((whole_seqs.load() & clean_seqs) != clean_seqs &&
               std::chrono::steady_clock::now() < until) {
            for (auto& v : tail) v = static_cast<float>(noise(rng));
            rx.feedAudio(tail.data(), tail.size());
            tail_fed += tail.size();
            std::this_thread::sleep_until(tail_t0 +
                                          std::chrono::microseconds(tail_fed * 1000000 / kFs));
        }
        rx.setConnected(false);
        const uint32_t whole = whole_seqs.load();
        const int clean_whole = static_cast<int>(std::bitset<32>(whole & clean_seqs).count());
        const int raced_whole = static_cast<int>(std::bitset<32>(whole & ~clean_seqs).count());
        const bool ok = clean_whole == kCleanBursts;
        std::printf("%s %d of %d bursts whole after the race (%d of %d raced ones; %d groups, %d frames); "
                    "data mode set %lld times from another thread\n",
                    ok ? "[PASS]" : "[FAIL]", clean_whole, kCleanBursts, raced_whole,
                    kBursts - kCleanBursts, groups.load(), frames.load(), sets.load());
        return ok ? 0 : 1;
    }

    if (mode == "encoder") {
        // The protocol keys a queued frame on the main loop OUTSIDE its mutex (ProtocolEngine::tick ->
        // on_tx_data_ -> ModemEngine::transmit -> StreamingEncoder), while a frame delivered on a
        // decode thread changes the session under that mutex (onRxData -> Connection ->
        // setConnected / setWaveformMode / setDataMode -> StreamingEncoder::setMode /
        // setOFDMConfig / setDataMode, which rebuild the encoder's waveform). Here one thread
        // transmits frames as the tick does and another makes the session changes.
        ModemEngine m;
        m.setLogPrefix("ALPHA");
        m.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = m.getFixedFrameCodewords();
        std::atomic<bool> done{false};
        std::atomic<int> changes{0};
        std::thread session([&] {
            int k = 0;
            while (!done.load()) {
                m.setWaveformMode(k % 2 ? protocol::WaveformMode::MC_DPSK
                                        : protocol::WaveformMode::OFDM_CHIRP);
                m.setDataMode(k % 3 ? Modulation::QPSK : Modulation::QAM16,
                              k % 3 ? CodeRate::R1_2 : CodeRate::R2_3);
                if (k % 5 == 4) {
                    m.setConnected(false);
                    m.setConnected(true);
                    m.setHandshakeComplete(true);
                }
                ++k;
                changes.fetch_add(1);
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        });
        int sent = 0, attempts = 0;
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(20);
        while (std::chrono::steady_clock::now() < until) {
            ++attempts;
            const std::string text = "encoder frame " + std::to_string(sent);
            const auto audio = m.transmit(protocol::v2::makeFixedDataFrame(
                                              "ALPHA", "BRAVO", static_cast<uint16_t>(sent + 1),
                                              Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                              .serialize());
            if (!audio.empty()) ++sent;
        }
        done.store(true);
        session.join();
        std::printf("[PASS] %d of %d frames encoded while the session changed %d times (no crash)\n",
                    sent, attempts, changes.load());
        return 0;
    }

    if (mode == "callsign") {
        // BUG-FILTER-CALLSIGN-CROSS-THREAD: deliverFrame (on the decode thread) matches every decoded
        // frame against the live callsign, which the GUI's settings or the TNC host's MYCALL change
        // at runtime (ModemEngine::setLocalCallsign). Here a host thread changes it, to a value past
        // the small-string buffer and back, while the decode thread delivers CONNECTs. The host
        // flips to the long callsign and straight back, and sleeps on BRAVO: the writes keep racing
        // the delivery, and a CONNECT addressed to BRAVO is delivered unless it lands inside the flip
        // (sleeping on each value half the time let only half the CONNECTs through: under ASan two
        // decode, and the test failed one run in four once the CONNECT replaced the unaddressed PING).
        ModemEngine m;
        m.setLogPrefix("BRAVO");
        m.setLocalCallsign("BRAVO");
        m.setSynchronousMode(false);
        std::atomic<int> heard{0};
        countConnects(m, heard);
        std::atomic<bool> done{false};
        std::atomic<int> changes{0};
        std::thread host([&] {
            while (!done.load()) {
                m.setLocalCallsign("BRAVO-A-HOST-MYCALL-LONGER-THAN-SSO");
                m.setLocalCallsign("BRAVO");
                changes.fetch_add(2);
                std::this_thread::sleep_for(std::chrono::microseconds(300));
            }
        });
        for (int pass = 0; pass < 3; ++pass) {
            for (size_t i = 0; i < air.size(); i += kChunk) {
                m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        done.store(true);
        host.join();
        const bool ok = heard.load() > 0;
        std::printf("%s CONNECTs delivered while the host changed the callsign %d times: %d\n",
                    ok ? "[PASS]" : "[FAIL]", changes.load(), heard.load());
        return ok ? 0 : 1;
    }

    if (mode == "listener") {
        // BUG-LISTENER-SETTINGS-CROSS-THREAD: every session start (setConnected -> updateDualListen)
        // and every dual-listen role flip (setWaveformMode) re-applies the engine's stored decoder
        // settings (applyStoredDecoderSettings) to the listener, whose decode thread is running:
        // the log prefix (a std::string its threads print), the HARQ buffer, burst transport, the
        // carrier-LDPC flag, real-time audio. Here a session thread cycles connect / flip / end and
        // changes those settings (the log prefix as a runtime callsign change does, longer than the
        // small-string buffer so it reallocates) while the feeding thread drives both decoders.
        ModemEngine tx;
        tx.setLogPrefix("ALPHA");
        tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        std::vector<float> ofdm(kFs / 2, 0.0f);
        for (int k = 0; k < 16; ++k) {
            const std::string text = "listener frame " + std::to_string(k);
            const auto frame = tx.transmit(protocol::v2::makeFixedDataFrame(
                                               "ALPHA", "BRAVO", static_cast<uint16_t>(k + 1),
                                               Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                               .serialize());
            ofdm.insert(ofdm.end(), frame.begin(), frame.end());
            ofdm.insert(ofdm.end(), kFs / 4, 0.0f);
            if (k % 4 == 3) ofdm.insert(ofdm.end(), air.begin(), air.begin() + air.size() / 6);
        }
        for (auto& v : ofdm) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        fec::SoftCombineBuffer harq_a, harq_b;
        rx.setSoftCombineBuffer(&harq_a);
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        std::atomic<bool> done{false};
        std::atomic<int> cycles{0};
        std::thread session([&] {
            int k = 0;
            while (!done.load()) {
                rx.setLogPrefix(k % 2 ? "BRAVO" : "BRAVO-AFTER-A-CALLSIGN-CHANGE-" + std::to_string(k % 7));
                rx.setSoftCombineBuffer(k % 2 ? &harq_a : &harq_b);
                rx.setCarrierLdpcInterleaver(k % 3 == 0);
                rx.setBurstTransportRxEnabled(k % 5 != 0);
                // A role flip (modem_mode.cpp, applyStoredDecoderSettings on the new listener).
                rx.setWaveformMode(k % 2 ? protocol::WaveformMode::MC_DPSK
                                         : protocol::WaveformMode::OFDM_CHIRP);
                if (k % 4 == 3) {
                    // A session ends and the next starts: updateDualListen re-applies to the
                    // listener whose thread is still running.
                    rx.setConnected(false);
                    rx.setWaveformMode(protocol::WaveformMode::OFDM_CHIRP);
                    rx.setConnected(true);
                }
                ++k;
                cycles.fetch_add(1);
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
            }
        });
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t i = 0; i < ofdm.size(); i += kChunk) {
                rx.feedAudio(ofdm.data() + i, std::min(kChunk, ofdm.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        done.store(true);
        session.join();
        rx.setConnected(false);
        std::printf("[PASS] listener settings re-applied %d times while both decoders ran (no "
                    "crash; run under TSan for the race verdict)\n",
                    cycles.load());
        return 0;
    }

    if (mode == "callbacks") {
        // H1 (Layer 5 audit, INV-DECODER-CALLBACKS-001): the decoders' std::function callbacks were
        // reassigned while their decode threads called them - every protocol callback the binding
        // installed re-ran the role wiring on every decoder slot, and so did the session start that
        // created the dual-listen listener beside a running primary. Assigning a std::function while
        // another thread calls it is a data race (a torn call target can crash). Here the station
        // has been listening (its primary's decode thread runs) when its session starts on a thread
        // of its own, which then keeps re-installing every protocol callback and crossing the
        // session's waveform (the role flip), while both decoders deliver MC-DPSK and OFDM DATA
        // frames and a listener's delivery is followed on its decode thread (rx waveform observed
        // -> crossing, as Connection::noteRxWaveform). Run under TSan for the race verdict; a plain
        // build checks that it decodes.
#if defined(__SANITIZE_THREAD__) || defined(__SANITIZE_ADDRESS__)
        constexpr bool kSanitized = true;
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer) || __has_feature(address_sanitizer)
        constexpr bool kSanitized = true;
#else
        constexpr bool kSanitized = false;
#endif
#else
        constexpr bool kSanitized = false;
#endif
        const uint32_t alpha = protocol::v2::hashCallsign("ALPHA");
        const uint32_t bravo = protocol::v2::hashCallsign("BRAVO");
        // ALPHA's session: compact MC-DPSK DATA frames at the follow's down geometry (8 carriers,
        // 1024 samples/symbol, 3 codewords; DQPSK, which the listener's first-frame retry reads)
        // and OFDM DATA frames (QPSK R1/2, each behind the full dual chirp, as after an up-crossing).
        ModemEngine ofdm_tx;
        ofdm_tx.setLogPrefix("ALPHA");
        ofdm_tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = ofdm_tx.getFixedFrameCodewords();
        ModemEngine mc_tx;
        mc_tx.setLogPrefix("ALPHA");
        mc_tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
        mc_tx.setMcDpskSessionAddresses(alpha, bravo);
        mc_tx.crossConnectedWaveform(protocol::WaveformMode::MC_DPSK, Modulation::DQPSK, CodeRate::R1_4,
                                     3, 8, 1024);
        std::vector<std::vector<float>> frames;
        for (int k = 0; k < 9; ++k) {
            const uint16_t seq = static_cast<uint16_t>(k + 1);
            std::vector<float> frame;
            if (k % 3 == 2) {
                ofdm_tx.crossConnectedWaveform(protocol::WaveformMode::MC_DPSK, Modulation::DBPSK,
                                               CodeRate::R1_4, 3, 8, 1024);
                ofdm_tx.crossConnectedWaveform(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK,
                                               CodeRate::R1_2, cw, 0, 0);
                const std::string text = "callbacks ofdm " + std::to_string(seq);
                frame = ofdm_tx.transmit(protocol::v2::makeFixedDataFrame(
                                             "ALPHA", "BRAVO", seq, Bytes(text.begin(), text.end()),
                                             CodeRate::R1_2, cw)
                                             .serialize());
            } else {
                frame = mc_tx.transmit(
                    protocol::v2::DataFrame::makeData("ALPHA", "BRAVO", seq, "callbacks mc " +
                                                                              std::to_string(seq))
                        .serialize());
            }
            frame.insert(frame.end(), kFs / 4, 0.0f);
            for (auto& v : frame) v += static_cast<float>(noise(rng));
            frames.push_back(std::move(frame));
        }

        std::atomic<int> delivered{0}, groups{0}, follows{0}, installs{0}, other_calls{0};
        // Owned, so it is destroyed (its decode threads stopped) before the lambdas it calls.
        auto rx_owner = std::make_unique<ModemEngine>();
        ModemEngine& rx = *rx_owner;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        auto cross = [&](protocol::WaveformMode to) {
            if (to == protocol::WaveformMode::MC_DPSK) {
                rx.crossConnectedWaveform(to, Modulation::DBPSK, CodeRate::R1_4, 3, 8, 1024);
            } else {
                rx.crossConnectedWaveform(to, Modulation::QPSK, CodeRate::R1_2, cw, 0, 0);
            }
        };
        // What wireModemToProtocol installs: every engine-level target a decode thread calls (the
        // event sink, INV-RX-EVENT-001, and the per-kind views of its stream).
        std::atomic<int> sink_events{0};
        auto install = [&] {
            rx.setRxEventSink([&](const rx_event::RxEvent&) { sink_events.fetch_add(1); });
            rx.setRawDataCallback([&](const Bytes&, bool, const SnrReading&) { delivered.fetch_add(1); });
            rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t,
                                         uint8_t, bool) { groups.fetch_add(1); });
            rx.setAnchoredBurstNoGroupCallback([&](bool) { other_calls.fetch_add(1); });
            rx.setBurstOutcomeUnknownCallback([&] { other_calls.fetch_add(1); });
            rx.setMcDpskFrameLostCallback([&](int) { other_calls.fetch_add(1); });
            rx.setMcDpskBurstTailLostCallback([&](int) { other_calls.fetch_add(1); });
            rx.setMcDpskMarginCallback([&](bool) { other_calls.fetch_add(1); });
            rx.setMcDpskGeometryCallback([&](int) { other_calls.fetch_add(1); });
            rx.setDescriptorModeChangeCallback([&](Modulation, CodeRate, int) { other_calls.fetch_add(1); });
            rx.setBurstWindowAnchorCallback([&](uint8_t, uint16_t) { other_calls.fetch_add(1); });
            rx.setDataSyncAcceptedCallback([&](float) { other_calls.fetch_add(1); });
            rx.setRxFrameWaveformCallback([&](bool, Modulation) { other_calls.fetch_add(1); });
            rx.setDecodeObserver([&](const DecodeResult&) { other_calls.fetch_add(1); });
            rx.setStatusCallback([&](const std::string&) { other_calls.fetch_add(1); });
            // The connection follows the peer to a listener's waveform inside the delivery: the
            // role flip, on the decode thread.
            rx.setRxWaveformObservedCallback([&](protocol::WaveformMode to) {
                follows.fetch_add(1);
                cross(to);
            });
            installs.fetch_add(1);
        };
        install();  // at the station's start, as StationCore::install does
        // A frame's audio, then until it is delivered (bounded): under a sanitizer the decoders run
        // far slower than the audio.
        const int wait_ms = kSanitized ? 20000 : 3000;
        auto feedFrame = [&](const std::vector<float>& audio) {
            const int before = delivered.load();
            for (size_t i = 0; i < audio.size(); i += kChunk) {
                rx.feedAudio(audio.data() + i, std::min(kChunk, audio.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            for (int w = 0; w < wait_ms / 10 && delivered.load() == before; ++w) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        };

        // The station listens before its first session: the primary's decode thread runs (and
        // delivers a caller's first CONNECT, followed by the silence its reply would fill).
        ModemEngine first_caller;
        first_caller.setLogPrefix("ALPHA");
        const auto first_call = first_caller.transmit(call);
        std::vector<float> listening(kFs / 2, 0.0f);
        listening.insert(listening.end(), first_call.begin(), first_call.end());
        listening.insert(listening.end(), 3 * kFs, 0.0f);
        for (auto& v : listening) v += static_cast<float>(noise(rng));
        feedFrame(listening);
        const int heard_idle = delivered.load();
        std::atomic<bool> joined{false}, done{false};
        std::atomic<int> cross_requests{0};
        std::thread session([&] {
            // The session starts beside the running primary: the dual-listen listener is created.
            rx.setMcDpskSessionAddresses(bravo, alpha);
            rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
            rx.setFixedFrameCodewords(cw);
            joined.store(true);
            int crossed = 0;
            while (!done.load()) {
                install();
                // Between frames, the session crosses to the other waveform (a receiver-commanded
                // crossing, from the protocol tick): the decoders' roles flip.
                if (cross_requests.load() > crossed) {
                    ++crossed;
                    cross(rx.getWaveformMode() == protocol::WaveformMode::MC_DPSK
                              ? protocol::WaveformMode::OFDM_CHIRP
                              : protocol::WaveformMode::MC_DPSK);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
        while (!joined.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        for (const auto& frame : frames) {
            feedFrame(frame);
            cross_requests.fetch_add(1);
        }
        done.store(true);
        session.join();
        rx.setConnected(false);
        rx_owner.reset();
        const int in_session = delivered.load() - heard_idle;
        // Under a sanitizer the race is the verdict (the decoders may lag the audio).
        // Every delivered frame reached the sink first (its view fires after it).
        const bool ok = sink_events.load() >= delivered.load() &&
                        (kSanitized || (heard_idle > 0 && in_session >= 3));
        std::printf("%s callbacks re-installed %d times while both decoders ran: %d CONNECT before "
                    "the session, %d of %zu session frame(s) delivered, %d follow crossing(s), %d "
                    "other callback(s), %d sink event(s)\n",
                    ok ? "[PASS]" : "[FAIL]", installs.load(), heard_idle, in_session, frames.size(),
                    follows.load(), other_calls.load(), sink_events.load());
        return ok ? 0 : 1;
    }

    if (mode == "getters") {
        // BUG-DECODER-MOD-GETTER-UNLOCKED: the GUI's RX panel (app.cpp), the monitor and replay read
        // the decoder's modulation / code rate while the decode thread writes them (applies at its
        // boundary, rung trials, the monitor rung ladder inside a pass). Here a session thread
        // moves the data mode between two profiles while the engine's decode thread decodes OFDM
        // frames, and a third thread polls the getters. Every pair read must be one the decoder
        // was at - never one profile's modulation with the other's rate. Under TSan the unlocked
        // field reads reported; the published word does not.
        ModemEngine tx;
        tx.setLogPrefix("ALPHA");
        tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        std::vector<float> ofdm(kFs / 2, 0.0f);
        for (int k = 0; k < 16; ++k) {
            const std::string text = "getter frame " + std::to_string(k);
            const auto frame = tx.transmit(protocol::v2::makeFixedDataFrame(
                                               "ALPHA", "BRAVO", static_cast<uint16_t>(k + 1),
                                               Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                               .serialize());
            ofdm.insert(ofdm.end(), frame.begin(), frame.end());
            ofdm.insert(ofdm.end(), kFs / 4, 0.0f);
        }
        for (auto& v : ofdm) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const std::pair<Modulation, CodeRate> a{Modulation::QPSK, CodeRate::R1_2};
        const std::pair<Modulation, CodeRate> b{Modulation::QAM16, CodeRate::R2_3};
        const auto start = rx.getDecoderDataMode();
        std::atomic<bool> done{false};
        std::atomic<long long> reads{0}, seen_a{0}, seen_b{0}, foreign{0};
        std::thread session([&] {
            int k = 0;
            while (!done.load()) {
                const auto& p = (k++ % 2) ? b : a;
                rx.setDataMode(p.first, p.second);
                std::this_thread::sleep_for(std::chrono::milliseconds(7));
            }
        });
        std::thread poller([&] {
            while (!done.load()) {
                const auto p = rx.getDecoderDataMode();
                const Modulation m = rx.getDecoderModulation();
                const CodeRate r = rx.getDecoderCodeRate();
                (void)m;
                (void)r;
                reads.fetch_add(1);
                if (p == a) {
                    seen_a.fetch_add(1);
                } else if (p == b) {
                    seen_b.fetch_add(1);
                } else if (p != start) {
                    if (foreign.fetch_add(1) < 5) {
                        std::printf("  read %s %s - neither profile set\n", modulationToString(p.first),
                                    codeRateToString(p.second));
                    }
                }
                std::this_thread::yield();
            }
        });
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t i = 0; i < ofdm.size(); i += kChunk) {
                rx.feedAudio(ofdm.data() + i, std::min(kChunk, ofdm.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        done.store(true);
        session.join();
        poller.join();
        rx.setConnected(false);
        const bool ok = foreign.load() == 0 && seen_a.load() > 0 && seen_b.load() > 0;
        std::printf("%s decoder data-mode getters polled from a third thread: %lld reads, %lld at "
                    "QPSK R1/2, %lld at 16QAM R2/3, %lld neither\n",
                    ok ? "[PASS]" : "[FAIL]", reads.load(), seen_a.load(), seen_b.load(),
                    foreign.load());
        return ok ? 0 : 1;
    }

    if (mode == "toneack") {
        // The session STARTS on the feeding thread: a tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001)
        // is detected by the tone monitor inside ModemEngine::feedAudio, and its callback
        // (wireModemToProtocol: noteConnectAckToneHeard, then Connection::onToneBurstAck ->
        // enterConnected -> applyConnectionStateToModem / the Waveform and DataMode actions) runs
        // setConnected(true) and the session's waveform on that thread, while the engine's decode
        // thread works on the OFDM frames after it, and the main loop (a thread of its own here) ends
        // the previous session and arms the next CONNECT_ACK wait. Each cycle: silence (our CONNECT
        // on the air), the tone CONNECT_ACK, OFDM DATA frames of the session.
        namespace tba = ultra::waveform::tone_burst_ack;
        const uint16_t domain = protocol::v2::connectAckCrcDomain(
            protocol::v2::hashCallsign("ALPHA"), protocol::v2::hashCallsign("BRAVO"));
        ModemEngine responder;
        responder.setLogPrefix("BRAVO");
        ModemEngine data_tx;
        data_tx.setLogPrefix("BRAVO");
        data_tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = data_tx.getFixedFrameCodewords();
        protocol::v2::ConnectAckTone word;
        word.waveform = protocol::WaveformMode::OFDM_CHIRP;
        word.modulation = Modulation::QPSK;
        word.code_rate = CodeRate::R1_2;
        word.cw_count = static_cast<uint8_t>(cw);
        constexpr int kCycles = 8;
        std::vector<float> cycle_air;
        std::vector<size_t> cycle_start, tone_start;
        for (int c = 0; c < kCycles; ++c) {
            cycle_start.push_back(cycle_air.size());
            cycle_air.insert(cycle_air.end(), kFs, 0.0f);
            tone_start.push_back(cycle_air.size());
            const auto tone = responder.transmitConnectAckTone(
                protocol::v2::connectAckTonePayload(protocol::v2::packConnectAckWord(word)), 100,
                domain, false);
            cycle_air.insert(cycle_air.end(), tone.begin(), tone.end());
            cycle_air.insert(cycle_air.end(), kFs / 4, 0.0f);
            for (int k = 0; k < 4; ++k) {
                const std::string text = "cycle " + std::to_string(c) + " frame " + std::to_string(k);
                const auto frame = data_tx.transmit(
                    protocol::v2::makeFixedDataFrame("BRAVO", "ALPHA",
                                                     static_cast<uint16_t>(c * 4 + k + 1),
                                                     Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                        .serialize());
                cycle_air.insert(cycle_air.end(), frame.begin(), frame.end());
                cycle_air.insert(cycle_air.end(), kFs / 4, 0.0f);
            }
        }
        for (auto& v : cycle_air) v += static_cast<float>(noise(rng));

        ModemEngine rx;
        rx.setLogPrefix("ALPHA");
        rx.setLocalCallsign("ALPHA");
        rx.setSynchronousMode(false);
        std::atomic<int> tones_heard{0};
        std::atomic<int> frames_heard{0};
        rx.setRawDataCallback([&](const Bytes&) { frames_heard.fetch_add(1); });
        rx.setToneBurstAckCallback([&](const tba::ToneBurstAckDetection& d) {
            // On the feeding thread, inside feedAudio: the connect path of a tone CONNECT_ACK.
            rx.noteConnectAckToneHeard(d.frequency_offset_hz, d.symbol_ms_used);
            rx.setConnected(true);
            rx.setWaveformMode(protocol::WaveformMode::OFDM_CHIRP);
            rx.setDataMode(Modulation::QPSK, CodeRate::R1_2);
            rx.setFixedFrameCodewords(cw);
            rx.setHandshakeComplete(true);
            tones_heard.fetch_add(1);
        });
        // The main loop: the previous session ends at the cycle's start (DISCONNECTED's actions),
        // the CONNECT_ACK wait is armed when our CONNECT has gone out.
        std::atomic<int> end_session{0}, arm_wait{0};
        std::atomic<bool> done{false};
        std::thread main_loop([&] {
            int ended = 0, armed = 0;
            while (!done.load()) {
                if (end_session.load() > ended) {
                    ++ended;
                    rx.setConnected(false);
                    rx.setWaveformMode(protocol::WaveformMode::OFDM_CHIRP);
                    rx.setConnectWaveform(protocol::WaveformMode::MC_DPSK);
                    rx.endCall();
                }
                if (arm_wait.load() > armed) {
                    ++armed;
                    rx.expectConnectAckTone(domain, 20000, false);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
        size_t next_cycle = 0, next_tone = 0;
        for (size_t i = 0; i < cycle_air.size(); i += kChunk) {
            if (next_cycle < cycle_start.size() && cycle_start[next_cycle] < i + kChunk) {
                ++next_cycle;
                end_session.fetch_add(1);
            }
            if (next_tone < tone_start.size() && tone_start[next_tone] < i + kChunk) {
                ++next_tone;
                arm_wait.fetch_add(1);
            }
            rx.feedAudio(cycle_air.data() + i, std::min(kChunk, cycle_air.size() - i));
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        done.store(true);
        main_loop.join();
        rx.setConnected(false);
        const bool ok = tones_heard.load() >= kCycles - 1;
        std::printf("%s tone CONNECT_ACKs heard on the feeding thread: %d of %d cycles (sessions "
                    "entered there, under the decode thread); data frames delivered: %d of %d\n",
                    ok ? "[PASS]" : "[FAIL]", tones_heard.load(), kCycles, frames_heard.load(),
                    kCycles * 4);
        return ok ? 0 : 1;
    }

    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(mode == "sync");  // otherwise as the GUI and ultra_tnc run it
    std::atomic<int> connects_heard{0};
    countConnects(m, connects_heard);

    std::atomic<bool> stop{false};
    if (same_thread) stop.store(true);
    std::thread resetter([&] {
        bool connected = false;
        while (!stop.load()) {
            connected = !connected;
            m.setConnected(connected);
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        m.setConnected(false);
    });
    // Paced at 10x real time so the decode thread keeps up and the decoders work on every CONNECT.
    for (int pass = 0; pass < 3; ++pass) {
        for (size_t i = 0; i < air.size(); i += kChunk) {
            m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            if (same_thread) m.setConnected(((i / kChunk) & 1) != 0);
            if (mode == "sync") m.processRxBuffer();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    stop.store(true);
    resetter.join();
    m.setConnected(false);

    // Afterwards, undisturbed: the receiver still hears a CONNECT.
    const int before = connects_heard.load();
    for (size_t i = 0; i < air.size(); i += kChunk) {
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        if (mode == "sync") m.processRxBuffer();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const bool hears = connects_heard.load() > before;
    std::printf("%s the receiver still hears CONNECTs after feeds raced the session-end reset "
                "(%d during, %d after)\n",
                hears ? "[PASS]" : "[FAIL]", before, connects_heard.load() - before);
    return hears ? 0 : 1;
}
