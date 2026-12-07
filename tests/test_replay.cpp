#include "diagnostics/audio_ring.hpp"
#include "diagnostics/report_bundle.hpp"
#include "gui/modem/modem_engine.hpp"
#include "helpers/temp_dir.hpp"
#include "replay/bundle_loader.hpp"
#include "replay/divergence_report.hpp"
#include "replay/event_timeline.hpp"
#include "replay/replay_runner.hpp"

#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace {

namespace v2 = ultra::protocol::v2;

int tests_run = 0;
int tests_failed = 0;

#define CHECK(cond, msg) \
    do { \
        ++tests_run; \
        if (!(cond)) { \
            ++tests_failed; \
            std::cout << "FAIL: " << msg << "\n"; \
            return; \
        } \
    } while (0)

ultra::replay::ModeSpec mode(int64_t t_ms = 0) {
    ultra::replay::ModeSpec m;
    m.t_ms = t_ms;
    m.waveform = ultra::protocol::WaveformMode::OFDM_CHIRP;
    m.has_waveform = true;
    m.modulation = ultra::Modulation::D8PSK;
    m.has_modulation = true;
    m.code_rate = ultra::CodeRate::R3_4;
    m.has_code_rate = true;
    m.cw_count = 4;
    m.has_cw_count = true;
    m.connected = true;
    m.has_connected = true;
    return m;
}

ultra::replay::FrameObservation frame(int seq, int cw_ok, bool fail = false) {
    ultra::replay::FrameObservation f;
    f.origin = ultra::replay::FrameObservation::Origin::Live;
    f.t_ms = 1000 + seq * 10;
    f.frame_seq = seq;
    f.has_frame_seq = true;
    f.decode_failed = fail;
    f.mode = mode();
    f.frame_type = fail ? "" : "DATA";
    f.payload_len = 180;
    f.total_cw = 4;
    f.cw_ok = cw_ok;
    f.cw_failed = 4 - cw_ok;
    f.snr_db = 15.0f;
    f.sync_corr = 0.90f;
    f.llr_abs_mean = 2.0f;
    return f;
}

ultra::replay::FrameObservation typedFrame(int seq,
                                           const std::string& type,
                                           int64_t t_ms,
                                           size_t frame_bytes = 20) {
    auto f = frame(seq, type == "DATA_END" ? 4 : 1);
    f.t_ms = t_ms;
    f.frame_type = type;
    f.frame_bytes = static_cast<int>(frame_bytes);
    if (type == "ACK") {
        f.payload_len = 0;
        f.total_cw = 1;
        f.cw_ok = 1;
        f.cw_failed = 0;
    }
    return f;
}

void appendSilence(std::vector<float>& samples, size_t count) {
    samples.insert(samples.end(), count, 0.0f);
}

ultra::diagnostics::AudioRingSnapshot snapshotFromFloatAudio(
    const std::vector<float>& samples) {
    ultra::diagnostics::Pcm16Ring ring(samples.size() + 16, 48000);
    ring.push(ultra::SampleSpan(samples.data(), samples.size()));
    return ring.snapshot();
}

ultra::replay::ParsedTimeline liveWith(std::vector<ultra::replay::FrameObservation> frames) {
    ultra::replay::ParsedTimeline live;
    live.initial_mode = mode();
    live.initial_mode_assumed = false;
    live.mode_events.push_back(mode(12300));
    live.live_frames = std::move(frames);
    return live;
}

ultra::replay::ReplayTimeline replayWith(std::vector<ultra::replay::FrameObservation> frames) {
    ultra::replay::ReplayTimeline replay;
    for (auto& f : frames) {
        f.origin = ultra::replay::FrameObservation::Origin::Replay;
    }
    replay.mode_events.push_back(mode(12300));
    replay.frames = std::move(frames);
    return replay;
}

void test_bundle_loader_and_timeline_parse() {
    ultra::test::TempDir tmp("ultra_replay_bundle");
    CHECK(tmp.valid(), "temp dir should be available");

    ultra::diagnostics::AudioRingSnapshot rx;
    rx.sample_rate = 48000;
    rx.samples = {0, 100, -100, 0};

    ultra::diagnostics::BundleBuildInput input;
    input.output_path = tmp.child("report.zip");
    input.staging_dir = tmp.child("staging");
    input.manifest_json =
        "{\"schema\":1,\"session_id\":\"abc\","
        "\"initial_mode\":{\"waveform\":\"MC-DPSK\",\"mod\":\"DQPSK\",\"rate\":\"R1/4\",\"connected\":false},"
        "\"audio\":{\"sample_rate\":48000,\"rx_samples\":4,\"rx_dropped_samples\":0,\"start_t_ms\":250}}\n";
    input.events_jsonl =
        "{\"schema\":1,\"seq\":1,\"ts_utc\":\"2026-05-11T14:32:20.000Z\","
        "\"t_ms\":0,\"component\":\"session\",\"event\":\"session.state\","
        "\"privacy\":\"redacted\",\"fields\":{\"state\":\"listening\"}}\n"
        "{\"schema\":1,\"seq\":2,\"ts_utc\":\"2026-05-11T14:32:32.300Z\","
        "\"t_ms\":12300,\"component\":\"protocol\",\"event\":\"waveform.negotiated\","
        "\"privacy\":\"redacted\",\"fields\":{\"waveform\":\"OFDM_CHIRP\",\"mod\":\"D8PSK\",\"rate\":\"R3/4\",\"cw\":4}}\n"
        "{\"schema\":1,\"seq\":3,\"ts_utc\":\"2026-05-11T14:32:38.342Z\","
        "\"t_ms\":18342,\"component\":\"phy\",\"event\":\"frame.rx\","
        "\"privacy\":\"redacted\",\"fields\":{\"waveform\":\"OFDM_CHIRP\",\"frame_type\":\"DATA\",\"seq\":17,"
        "\"payload_len\":180,\"total_cw\":4,\"cw_ok\":4,\"cw_failed\":0,\"snr_db\":15.8,"
        "\"fading_index\":0.41,\"sync_corr\":0.92,\"cfo_hz\":-3.1,\"llr_abs_mean\":2.4}}\n";
    input.rx_audio = rx;
    input.config_json = "{}\n";
    input.operator_log = "log\n";
    input.system_json = "{}\n";
    input.operator_note = "note\n";
    input.replay_readme = "replay\n";

    std::string error;
    CHECK(ultra::diagnostics::buildReportBundle(input, &error), error.c_str());
    auto bundle = ultra::replay::loadBundle(input.output_path);
    CHECK(bundle.initial_mode_available, "initial mode should parse from manifest");
    CHECK(bundle.audio_start_t_ms == 250, "audio start offset should parse");
    CHECK(!bundle.audio_start_assumed, "audio start offset should not be assumed");
    CHECK(std::filesystem::exists(bundle.rx_audio_path), "rx audio should be extracted");

    auto timeline = ultra::replay::parseEventTimeline(
        bundle.events_jsonl, bundle.initial_mode, bundle.initial_mode_available);
    CHECK(timeline.mode_events.size() == 2, "session state plus waveform event should form mode events");
    CHECK(timeline.live_frames.size() == 1, "one live frame should parse");
    CHECK(timeline.live_frames.front().has_frame_seq, "live frame seq should parse");
    CHECK(timeline.live_frames.front().frame_seq == 17, "live frame seq value should match");
}

void test_bundle_loader_infers_audio_start_from_dropped_samples() {
    ultra::test::TempDir tmp("ultra_replay_audio_start");
    CHECK(tmp.valid(), "temp dir should be available");

    ultra::diagnostics::AudioRingSnapshot rx;
    rx.sample_rate = 48000;
    rx.samples = {0, 0, 0, 0};

    ultra::diagnostics::BundleBuildInput input;
    input.output_path = tmp.child("report.zip");
    input.staging_dir = tmp.child("staging");
    input.manifest_json =
        "{\"schema\":1,\"session_id\":\"abc\","
        "\"audio\":{\"sample_rate\":48000,\"rx_samples\":4,"
        "\"rx_dropped_samples\":96000}}\n";
    input.rx_audio = rx;
    input.events_jsonl = "";
    input.config_json = "{}\n";
    input.operator_log = "log\n";
    input.system_json = "{}\n";
    input.operator_note = "note\n";
    input.replay_readme = "replay\n";

    std::string error;
    CHECK(ultra::diagnostics::buildReportBundle(input, &error), error.c_str());
    auto bundle = ultra::replay::loadBundle(input.output_path);
    CHECK(bundle.audio_start_t_ms == 2000,
          "legacy bundle audio start should infer from dropped samples");
    CHECK(!bundle.audio_start_assumed,
          "inferred audio start should be treated as usable for alignment");
}

void test_clean_session_matches_exactly() {
    auto live = liveWith({frame(17, 4), frame(18, 4)});
    auto replay = replayWith({frame(17, 4), frame(18, 4)});
    auto report = ultra::replay::compareTimelines(live, replay);
    CHECK(report.summary.live_frames == 2, "clean fixture should count live frames");
    CHECK(report.summary.replay_frames == 2, "clean fixture should count replay frames");
    CHECK(report.summary.exact_matches == 2, "clean fixture should match exactly");
    CHECK(report.summary.divergent == 0, "clean fixture should not diverge");
    CHECK(ultra::replay::renderTextReport(report).find("Exact matches:        2") != std::string::npos,
          "text report should include exact match count");
}

void test_json_lists_tone_ack_detections() {
    // tools/replay_corpus.sh fingerprints the "tone_ack_detections" array field by field.
    auto live = liveWith({frame(17, 4)});
    auto replay = replayWith({frame(17, 4)});
    ultra::replay::ToneAckObservation ack;
    ack.t_ms = 72572;
    ack.stream_offset = 3141117;
    ack.nack = true;
    ack.group_seq = 5;
    ack.frame_mask = 0xF140;
    ack.rate_hint = 3;
    ack.rung_cmd = 2;
    ack.move_epoch = 1;
    ack.symbol_ms = 100;
    ack.hamming_corrected_blocks = 3;
    replay.tone_acks.push_back(ack);
    auto report = ultra::replay::compareTimelines(live, replay);
    CHECK(report.tone_ack_detections.size() == 1, "report should carry the tone-ACK detections");
    const std::string json = ultra::replay::renderJsonReport(report);
    CHECK(json.find("\"tone_ack_detections\": [") != std::string::npos &&
              json.find("\"stream_offset\":3141117,\"type\":\"NACK\",\"group_seq\":5,"
                        "\"frame_mask\":61760,\"rate_hint\":3,\"rung_cmd\":2,"
                        "\"drive_advisory\":0,\"move_epoch\":1,\"symbol_ms\":100,"
                        "\"hamming_corrected_blocks\":3}") != std::string::npos,
          "JSON report should list each tone-ACK detection's fields");
    CHECK(ultra::replay::renderTextReport(report).find("Tone-ACK detections:  1") !=
              std::string::npos,
          "text report should count the tone-ACK detections");
}

void test_runner_replays_clean_mcdpsk_bundle() {
    ultra::test::TempDir tmp("ultra_replay_runner");
    CHECK(tmp.valid(), "temp dir should be available");

    // The CONNECT exactly as a station sends it (ModemEngine::transmit from the idle state, as
    // `ultra ptx connect` does); the replay hears it as the idle responder BRAVO.
    auto connect = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xFF, 0x00);
    ultra::gui::ModemEngine tx;
    auto encoded = tx.transmit(connect.serialize());
    CHECK(!encoded.empty(), "ModemEngine should produce replay fixture audio");

    std::vector<float> audio;
    appendSilence(audio, 48000);
    audio.insert(audio.end(), encoded.begin(), encoded.end());
    appendSilence(audio, 96000);

    ultra::diagnostics::BundleBuildInput input;
    input.output_path = tmp.child("runner.zip");
    input.staging_dir = tmp.child("runner_staging");
    input.manifest_json =
        "{\"schema\":1,\"session_id\":\"runner\","
        "\"local_call\":\"BRAVO\",\"peer_call\":\"ALPHA\","
        "\"initial_mode\":{\"waveform\":\"MC-DPSK\",\"mod\":\"DBPSK\","
        "\"rate\":\"R1/4\",\"cw\":1,\"connected\":false},"
        "\"audio\":{\"sample_rate\":48000,\"rx_samples\":" +
        std::to_string(audio.size()) + ",\"start_t_ms\":0}}\n";
    input.events_jsonl =
        "{\"schema\":1,\"seq\":1,\"t_ms\":0,\"component\":\"session\","
        "\"event\":\"session.state\",\"privacy\":\"redacted\","
        "\"fields\":{\"state\":\"started\"}}\n"
        "{\"schema\":1,\"seq\":2,\"t_ms\":3500,\"component\":\"protocol\","
        "\"event\":\"frame.rx\",\"privacy\":\"redacted\",\"fields\":{"
        "\"frame_type\":\"CONNECT\",\"seq\":0,\"bytes\":" +
        std::to_string(connect.serialize().size()) + "}}\n";
    input.rx_audio = snapshotFromFloatAudio(audio);
    input.config_json = "{}\n";
    input.operator_log = "log\n";
    input.system_json = "{}\n";
    input.operator_note = "note\n";
    input.replay_readme = "replay\n";

    std::string error;
    CHECK(ultra::diagnostics::buildReportBundle(input, &error), error.c_str());

    auto bundle = ultra::replay::loadBundle(input.output_path);
    auto live = ultra::replay::parseEventTimeline(
        bundle.events_jsonl, bundle.initial_mode, bundle.initial_mode_available);
    ultra::replay::ReplayOptions options;
    options.block_samples = 4800;
    options.drain_ms = 3000;
    auto replay = ultra::replay::runReplay(bundle, live, options);
    auto report = ultra::replay::compareTimelines(live, replay);

    CHECK(report.summary.live_frames == 1, "runner fixture should have one live frame");
    CHECK(report.summary.replay_frames == 1, "runner fixture should have one replay frame");
    if (report.summary.exact_matches != 1) {
        std::cout << ultra::replay::renderTextReport(report);
    }
    CHECK(report.summary.exact_matches == 1, "runner fixture should match exactly");
    CHECK(report.replay_frames.size() == 1, "report should carry the replay frame sequence");
    CHECK(report.replay_frames.front().payload_hash.size() == 16,
          "replay frame should carry a 64-bit payload hash");
    const std::string json = ultra::replay::renderJsonReport(report);
    CHECK(json.find("\"replay_frames\"") != std::string::npos &&
              json.find(report.replay_frames.front().payload_hash) != std::string::npos,
          "JSON report should list replay frames with their payload hash");
}

void test_gui_waveform_labels_parse() {
    // The GUI journals waveform.negotiated with its display labels (app.cpp waveformDisplayName
    // and the WAVEFORM_CHANGE names); a 500 Hz session must not replay as MC-DPSK.
    auto narrow = ultra::replay::parseWaveformMode("OFDM 500 Hz");
    CHECK(narrow && *narrow == ultra::protocol::WaveformMode::OFDM_NARROW,
          "\"OFDM 500 Hz\" should parse as OFDM_NARROW");
    auto wide = ultra::replay::parseWaveformMode("OFDM");
    CHECK(wide && *wide == ultra::protocol::WaveformMode::OFDM_CHIRP,
          "\"OFDM\" should parse as OFDM_CHIRP");
    auto fsk = ultra::replay::parseModulation("16FSK-F");
    CHECK(fsk && *fsk == ultra::Modulation::MFSK16_FAST, "\"16FSK-F\" should parse as MFSK16_FAST");
    auto mc = ultra::replay::parseWaveformMode("MC-DPSK 8 carriers");
    CHECK(mc && *mc == ultra::protocol::WaveformMode::MC_DPSK,
          "\"MC-DPSK 8 carriers\" should parse as MC_DPSK");
}

void test_live_decode_failed_but_replay_succeeds() {
    auto live_fail = frame(20, 0, true);
    live_fail.cw_failed = 4;
    auto replay_ok = frame(20, 4, false);
    auto report = ultra::replay::compareTimelines(liveWith({live_fail}), replayWith({replay_ok}));
    CHECK(report.summary.divergent == 1, "decode fail vs replay success should diverge");
    CHECK(!report.rows.empty(), "divergent report should have a row");
    CHECK(report.rows.front().reason.find("outcome mismatch") != std::string::npos,
          "divergence reason should identify outcome mismatch");
}

void test_replay_only_sync_is_flagged() {
    auto report = ultra::replay::compareTimelines(liveWith({frame(17, 4)}),
                                                 replayWith({frame(17, 4), frame(19, 4)}));
    CHECK(report.summary.exact_matches == 1, "shared frame should still match");
    CHECK(report.summary.replay_only == 1, "spurious replay sync should be replay-only");
    const std::string text = ultra::replay::renderTextReport(report);
    CHECK(text.find("REPLAY_ONLY") != std::string::npos,
          "text report should expose replay-only sync");
}

void test_reused_sequence_matches_by_type_and_time() {
    auto live_ack = typedFrame(2, "ACK", 104000);
    auto live_data = typedFrame(2, "DATA_END", 133000, 23);
    auto replay_ack = typedFrame(2, "ACK", 103600);
    auto replay_early_data = typedFrame(2, "DATA_END", 110000, 23);

    auto report = ultra::replay::compareTimelines(
        liveWith({live_ack, live_data}),
        replayWith({replay_ack, replay_early_data}));

    CHECK(report.summary.exact_matches == 1,
          "reused sequence should match the near ACK only");
    CHECK(report.summary.live_only == 1,
          "late live data with reused sequence should remain live-only");
    CHECK(report.summary.replay_only == 1,
          "early replay data with reused sequence should remain replay-only");
    CHECK(report.summary.divergent == 0,
          "reused sequence should not be reported as a frame-type mismatch");
}

void test_sparse_old_jsonl_degrades_gracefully() {
    ultra::replay::ModeSpec initial;
    const std::string jsonl =
        "{\"schema\":1,\"seq\":1,\"ts_utc\":\"2026-05-11T14:32:20Z\","
        "\"component\":\"phy\",\"event\":\"frame.rx\",\"privacy\":\"redacted\","
        "\"fields\":{\"snr_db\":15.4,\"cw_ok\":4,\"cw_failed\":0}}\n";
    auto timeline = ultra::replay::parseEventTimeline(jsonl, initial, false);
    CHECK(timeline.live_frames.size() == 1, "sparse frame should still parse");
    CHECK(!timeline.live_frames.front().has_frame_seq, "sparse frame should be unkeyed");
    auto report = ultra::replay::compareTimelines(timeline, replayWith({}));
    CHECK(report.summary.unkeyed_live == 1, "unkeyed live frame should be reported");
    CHECK(!report.warnings.empty(), "missing initial mode should warn");
}

} // namespace

int main() {
    test_bundle_loader_and_timeline_parse();
    test_bundle_loader_infers_audio_start_from_dropped_samples();
    test_clean_session_matches_exactly();
    test_json_lists_tone_ack_detections();
    test_runner_replays_clean_mcdpsk_bundle();
    test_live_decode_failed_but_replay_succeeds();
    test_replay_only_sync_is_flagged();
    test_reused_sequence_matches_by_type_and_time();
    test_sparse_old_jsonl_degrades_gracefully();
    test_gui_waveform_labels_parse();

    if (tests_failed != 0) {
        std::cout << "Replay tests failed: " << tests_failed << "\n";
        return 1;
    }
    std::cout << "Replay tests passed: " << tests_run << "\n";
    return 0;
}
