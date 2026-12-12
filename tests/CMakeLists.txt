# Test suite for ProjectUltra

# Test assertions stay live in EVERY build type. CI and the local default build are
# optimized (NDEBUG), and a test whose assert() compiles away passes without checking
# anything; ultra_enable_test_warnings() below re-enabled asserts only for the files on its
# list. Directory-scoped: production targets are defined at the top level and keep NDEBUG.
add_compile_options(${ULTRA_TEST_ASSERT_OPTION})

# Layer-by-layer OFDM primitive verification.
add_executable(test_layers test_layers.cpp)
target_link_libraries(test_layers PRIVATE ultra_core)
add_test(NAME Layers COMMAND test_layers)

add_executable(test_fft test_fft.cpp)
target_link_libraries(test_fft PRIVATE ultra_core)
add_test(NAME FFT COMMAND test_fft)

add_executable(test_dsp_primitives test_dsp_primitives.cpp)
target_link_libraries(test_dsp_primitives PRIVATE ultra_core)
add_test(NAME DSPPrimitives COMMAND test_dsp_primitives)

add_executable(test_channel_core_rng test_channel_core_rng.cpp)
target_link_libraries(test_channel_core_rng PRIVATE ota_channel_core)
add_test(NAME ChannelCoreRNG COMMAND test_channel_core_rng)

add_executable(test_impulse_blanker test_impulse_blanker.cpp)
target_include_directories(test_impulse_blanker PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME ImpulseBlanker COMMAND test_impulse_blanker)

# INV-MCDPSK-NOISE-BINS-001: per-symbol noise between the MC-DPSK carriers (SNR, fading, LLR weights).
add_executable(test_mcdpsk_noise_bins test_mcdpsk_noise_bins.cpp)
target_include_directories(test_mcdpsk_noise_bins PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_mcdpsk_noise_bins PRIVATE ultra_core ota_channel_core)
add_test(NAME McDpskNoiseBins COMMAND test_mcdpsk_noise_bins)

add_executable(test_channel_core_models test_channel_core_models.cpp)
target_link_libraries(test_channel_core_models PRIVATE ota_channel_core)
add_test(NAME ChannelCoreModels COMMAND test_channel_core_models)

# OTASim sample-clock offset between two soundcards (gui_qso_scenario.sh --clock-ppm).
add_executable(test_clock_offset_model test_clock_offset_model.cpp)
target_link_libraries(test_clock_offset_model PRIVATE ota_channel_core)
add_test(NAME ClockOffsetModel COMMAND test_clock_offset_model)

# OTASim: the sending radio's ALC and PA (gui_qso_scenario.sh --tx-pa).
add_executable(test_tx_pa_alc_model test_tx_pa_alc_model.cpp)
target_link_libraries(test_tx_pa_alc_model PRIVATE ota_channel_core)
add_test(NAME TxPaAlcModel COMMAND test_tx_pa_alc_model)

# Session clock-drift model behind in-burst member slicing (BUG-SCO-NOT-TRACKED-IN-BURST).
add_executable(test_sco_tracker test_sco_tracker.cpp)
target_include_directories(test_sco_tracker PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
add_test(NAME ScoTracker COMMAND test_sco_tracker)

add_executable(test_watterson_channel test_watterson_channel.cpp)
target_link_libraries(test_watterson_channel PRIVATE ota_channel_core)
add_test(NAME WattersonChannel COMMAND test_watterson_channel)

add_executable(test_watterson_proof test_watterson_proof.cpp)
target_link_libraries(test_watterson_proof PRIVATE ota_channel_core)
target_include_directories(test_watterson_proof PRIVATE
    ${CMAKE_SOURCE_DIR}/thirdparty/pocketfft)
add_test(NAME WattersonProof COMMAND test_watterson_proof)
# This statistical channel proof runs ~30 s locally but is FAR slower on CI runners:
# measured 508 s on the macOS CI runner and >600 s on Linux; the ASAN/UBSAN + coverage
# builds add another 3-5x on top of this FFT-heavy numerical code. 60 s, then 600 s,
# both timed out on CI — the lone red keeping main's matrix failing since May. The test
# is deterministic, so a large backstop won't mask a real hang (a genuine hang is still
# bounded by the 6 h job default); the margin just kills the flaky timeout. Its heaviest
# siblings (ToneBurstAckWatterson ~1985 s) carry no explicit timeout at all. Follow-up:
# the Monte-Carlo sample counts are over-provisioned and could be cut to run in ~1 min.
set_tests_properties(WattersonProof PROPERTIES TIMEOUT 5400)

add_executable(test_papr_reduction test_papr_reduction.cpp)
target_link_libraries(test_papr_reduction PRIVATE ota_channel_core)
target_include_directories(test_papr_reduction PRIVATE
    ${CMAKE_SOURCE_DIR}/thirdparty/pocketfft)
add_test(NAME PaprReduction COMMAND test_papr_reduction)

# Measured total-error LLR noise model (Student-t tail weight from data).
add_executable(test_measured_llr_noise test_measured_llr_noise.cpp)
target_include_directories(test_measured_llr_noise PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME MeasuredLlrNoise COMMAND test_measured_llr_noise)

# Frame-level turbo code (one codeword per OFDM data frame).
add_executable(test_turbo_codec test_turbo_codec.cpp)
target_link_libraries(test_turbo_codec PRIVATE ultra_core)
target_include_directories(test_turbo_codec PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME TurboCodec COMMAND test_turbo_codec)

add_executable(test_mcdpsk_frame test_mcdpsk_frame.cpp)
target_link_libraries(test_mcdpsk_frame PRIVATE ultra_core)
target_include_directories(test_mcdpsk_frame PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME MCDPSKFrame COMMAND test_mcdpsk_frame)

add_executable(test_turbo_data_frame test_turbo_data_frame.cpp)
target_link_libraries(test_turbo_data_frame PRIVATE ultra_core)
target_include_directories(test_turbo_data_frame PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME TurboDataFrame COMMAND test_turbo_data_frame)

# Preamble-less structure acquisition (chi detector on the production descriptor geometry).
add_executable(test_frame_structure_detector test_frame_structure_detector.cpp)
target_link_libraries(test_frame_structure_detector PRIVATE ultra_core)
target_include_directories(test_frame_structure_detector PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME FrameStructureDetector COMMAND test_frame_structure_detector)

# OFDM control-frame whitening (INV-FRAME-WHITEN-001): round trip of both forms, the receiver codec
# wrapper, and the descriptor's PAPR outlier removed.
add_executable(test_control_frame_whitening test_control_frame_whitening.cpp)
target_link_libraries(test_control_frame_whitening PRIVATE ultra_core)
target_include_directories(test_control_frame_whitening PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME ControlFrameWhitening COMMAND test_control_frame_whitening)

# LTS-pair frame CFO update (src/ofdm/lts_cfo_update.hpp): derived laws vs Monte Carlo.
add_executable(test_lts_cfo_update test_lts_cfo_update.cpp)
target_include_directories(test_lts_cfo_update PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_lts_cfo_update PRIVATE ultra_core)  # sync::chirpPhantomBoundHz
add_test(NAME LtsCfoUpdate COMMAND test_lts_cfo_update)

# INV-CFO-PHANTOM-001: the dual-chirp multipath CFO phantom bound from the chirp's own
# autocorrelation, against a numpy reference and the production detector on two-path chirps.
add_executable(test_chirp_phantom test_chirp_phantom.cpp)
target_include_directories(test_chirp_phantom PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_chirp_phantom PRIVATE ultra_core)
add_test(NAME ChirpPhantom COMMAND test_chirp_phantom)
set_tests_properties(ChirpPhantom PROPERTIES TIMEOUT 300)
# The production detector cross-check: 1728 dual-chirp detections, 15 s Release, beyond the sanitizer
# job's timeout under ASan/UBSan Debug (label slow: that job runs -LE slow; the Release jobs run it).
add_test(NAME ChirpPhantomDetector COMMAND test_chirp_phantom --detector)
set_tests_properties(ChirpPhantomDetector PROPERTIES LABELS slow TIMEOUT 300)

add_executable(test_real_hf_loop_channel test_real_hf_loop_channel.cpp)
target_link_libraries(test_real_hf_loop_channel PRIVATE ota_channel_core)
add_test(NAME RealHfLoopChannel COMMAND test_real_hf_loop_channel)

add_executable(test_channel_core_mixer test_channel_core_mixer.cpp)
target_link_libraries(test_channel_core_mixer PRIVATE ota_channel_core)
add_test(NAME ChannelCoreMixer COMMAND test_channel_core_mixer)

add_executable(test_session_context test_session_context.cpp)
target_link_libraries(test_session_context PRIVATE ota_channel_core)
add_test(NAME SessionContext COMMAND test_session_context)

# OTASim's per-path channel: two stations hear bit for bit what the per-receiver model gave them,
# a listen-only third station hears each at its own dial offset, through independent fades, with
# one noise floor. ~60 s of fading audio: "slow" (the sanitizer job skips it).
add_executable(test_session_paths test_session_paths.cpp)
target_link_libraries(test_session_paths PRIVATE ota_channel_core)
add_test(NAME SessionPaths COMMAND test_session_paths)
set_tests_properties(SessionPaths PROPERTIES LABELS slow TIMEOUT 600)

add_executable(test_session_half_duplex_blackout test_session_half_duplex_blackout.cpp)
target_link_libraries(test_session_half_duplex_blackout PRIVATE ota_channel_core)
add_test(NAME SessionHalfDuplexBlackout COMMAND test_session_half_duplex_blackout)

add_executable(test_session_manager test_session_manager.cpp)
target_link_libraries(test_session_manager PRIVATE ota_channel_core)
add_test(NAME SessionManager COMMAND test_session_manager)

add_executable(test_session_isolation test_session_isolation.cpp)
target_link_libraries(test_session_isolation PRIVATE ota_channel_core)
add_test(NAME SessionIsolation COMMAND test_session_isolation)

add_executable(test_auth_allowlist test_auth_allowlist.cpp)
target_link_libraries(test_auth_allowlist PRIVATE ota_simulator_service)
add_test(NAME AuthAllowlist COMMAND test_auth_allowlist)

add_executable(test_audio_packet test_audio_packet.cpp)
target_link_libraries(test_audio_packet PRIVATE ota_simulator_service)
add_test(NAME AudioPacket COMMAND test_audio_packet)

add_executable(test_audio_plane_ordering test_audio_plane_ordering.cpp)
target_link_libraries(test_audio_plane_ordering PRIVATE ota_simulator_service)
add_test(NAME AudioPlaneOrdering COMMAND test_audio_plane_ordering)

add_executable(test_grpc_service_smoke test_grpc_service_smoke.cpp)
target_link_libraries(test_grpc_service_smoke PRIVATE ota_simulator_service)
add_test(NAME GrpcServiceSmoke COMMAND test_grpc_service_smoke)

add_executable(test_otasim_serve_smoke test_otasim_serve_smoke.cpp)
target_link_libraries(test_otasim_serve_smoke PRIVATE ota_simulator_service)

add_executable(test_ultra_gui_ota_client test_ultra_gui_ota_client.cpp)
target_link_libraries(test_ultra_gui_ota_client PRIVATE ultra_otasim_client)
target_compile_definitions(test_ultra_gui_ota_client PRIVATE PROJECT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_ultra_tnc_sim_audio test_ultra_tnc_sim_audio.cpp)

add_executable(test_ofdm test_ofdm.cpp)
target_link_libraries(test_ofdm PRIVATE ultra_core)
add_test(NAME OFDM COMMAND test_ofdm)

# Basic audio path test (no OFDM/LDPC - just raw samples)
# Use this to verify audio path between laptops
add_executable(test_audio_basic test_audio_basic.cpp)
add_test(NAME AudioBasic COMMAND test_audio_basic)


# INV-CS-SPECTRAL-001: carrier sense with the processing gain of the modem's own signals.
add_executable(test_spectral_carrier_sense test_spectral_carrier_sense.cpp)
target_include_directories(test_spectral_carrier_sense PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_spectral_carrier_sense PRIVATE ultra_core)
add_test(NAME SpectralCarrierSense COMMAND test_spectral_carrier_sense)

add_executable(test_protocol test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE ultra_core)
add_test(NAME Protocol COMMAND test_protocol)

add_executable(test_tnc_session test_tnc_session.cpp)
target_link_libraries(test_tnc_session PRIVATE ultra_core ota_channel_core ultra_otasim_client)
if(SDL2_FOUND)
    target_sources(test_tnc_session PRIVATE
        ../tools/ultra_tnc_config.cpp
        ../src/gui/audio_engine.cpp
        ${ULTRA_STREAMING_DECODER_SOURCES}
        ../src/gui/modem/streaming_encoder.cpp
        ${ULTRA_MODEM_ENGINE_SOURCES}
    )
    target_include_directories(test_tnc_session PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/../tools
    )
    target_compile_definitions(test_tnc_session PRIVATE
        ULTRA_TNC_TESTING
        SDL_MAIN_HANDLED
    )
endif()
add_test(NAME TNCSession COMMAND test_tnc_session)
# Re-enabled 2026-11-23 (off since 2026-05-30): the stale cases were updated to the flush-batching
# default and the host-facing fixes, and the in-process two-engine integration case was removed -
# two real ultra_tnc stations over OTASim cover it (tools/tnc_scenario.py, UltraTncSimAudio).

# ultra_tnc config parsing — pure unit tests, no SDL/audio.
add_executable(test_ultra_tnc_config
    test_ultra_tnc_config.cpp
    ../tools/ultra_tnc_config.cpp
)
target_include_directories(test_ultra_tnc_config PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_ultra_tnc_config PRIVATE ultra_core ota_channel_core)
add_test(NAME UltraTNCConfig COMMAND test_ultra_tnc_config)

add_executable(test_ptt_driver
    test_ptt_driver.cpp
    ../src/ptt/serial_ptt.cpp
    ../src/ptt/serial_ptt_driver.cpp
    ../src/ptt/cat_ptt_driver.cpp
    ../src/ptt/ptt_driver_factory.cpp
)
if(HAMLIB_FOUND)
    target_sources(test_ptt_driver PRIVATE
        ../src/ptt/hamlib_rig_driver.cpp
        ../src/ptt/hamlib_rig_list.cpp
    )
endif()
target_include_directories(test_ptt_driver PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_ptt_driver PRIVATE ultra_core)
ultra_link_hamlib(test_ptt_driver)
add_test(NAME PttDriver COMMAND test_ptt_driver)

if(HAMLIB_FOUND)
    add_executable(test_hamlib_rig_driver
        test_hamlib_rig_driver.cpp
        ../src/ptt/serial_ptt.cpp
        ../src/ptt/serial_ptt_driver.cpp
        ../src/ptt/cat_ptt_driver.cpp
        ../src/ptt/ptt_driver_factory.cpp
        ../src/ptt/hamlib_rig_driver.cpp
        ../src/ptt/hamlib_rig_list.cpp
    )
    target_include_directories(test_hamlib_rig_driver PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )
    target_link_libraries(test_hamlib_rig_driver PRIVATE ultra_core)
    ultra_link_hamlib(test_hamlib_rig_driver)
    add_test(NAME HamlibRigDriver COMMAND test_hamlib_rig_driver)
endif()

add_executable(test_tnc_server test_tnc_server.cpp)
target_link_libraries(test_tnc_server PRIVATE ultra_core)
add_test(NAME TNCServer COMMAND test_tnc_server)

add_executable(test_tnc_console test_tnc_console.cpp)
target_link_libraries(test_tnc_console PRIVATE ultra_core)
add_test(NAME TNCConsole COMMAND test_tnc_console)

add_executable(test_diagnostics test_diagnostics.cpp)
target_include_directories(test_diagnostics PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_diagnostics PRIVATE ultra_core)
add_test(NAME Diagnostics COMMAND test_diagnostics)

add_executable(test_image_util test_image_util.cpp)
target_include_directories(test_image_util PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_compile_definitions(test_image_util PRIVATE
    PROJECT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)
target_link_libraries(test_image_util PRIVATE ultra_core)
add_test(NAME ImageUtil COMMAND test_image_util)

if(TARGET ultra_replay_lib)
    add_executable(test_replay
        test_replay.cpp
    )
    target_include_directories(test_replay PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/../tools
    )
    target_link_libraries(test_replay PRIVATE ultra_replay_lib ota_channel_core)
    add_test(NAME Replay COMMAND test_replay)
else()
    message(STATUS "Replay tests disabled: ultra_replay_lib target is not built")
endif()

if(SDL2_FOUND)
    add_executable(test_tnc_bridge
        test_tnc_bridge.cpp
        ../src/gui/audio_engine.cpp
    )
    target_include_directories(test_tnc_bridge PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )
    target_compile_definitions(test_tnc_bridge PRIVATE SDL_MAIN_HANDLED)
    target_link_libraries(test_tnc_bridge PRIVATE ultra_core)
    add_test(NAME TNCBridge COMMAND test_tnc_bridge)

    add_executable(test_audio_device_policy
        test_audio_device_policy.cpp
        ../src/gui/audio_engine.cpp
    )
    target_include_directories(test_audio_device_policy PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )
    target_compile_definitions(test_audio_device_policy PRIVATE SDL_MAIN_HANDLED)
    target_link_libraries(test_audio_device_policy PRIVATE ultra_core)
    add_test(NAME AudioDevicePolicy COMMAND test_audio_device_policy)

    # INV-TX-AIR-END-001: a transmission ends when its last sample is on the air.
    add_executable(test_audio_tx_playout
        test_audio_tx_playout.cpp
        ../src/gui/audio_engine.cpp
    )
    target_include_directories(test_audio_tx_playout PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )
    target_compile_definitions(test_audio_tx_playout PRIVATE SDL_MAIN_HANDLED)
    target_link_libraries(test_audio_tx_playout PRIVATE ultra_core)
    add_test(NAME AudioTxPlayout COMMAND test_audio_tx_playout)
else()
    message(STATUS "test_tnc_bridge disabled: SDL2 not found")
endif()

add_executable(test_connection_policy test_connection_policy.cpp)
target_link_libraries(test_connection_policy PRIVATE ultra_core)
add_test(NAME ConnectionPolicy COMMAND test_connection_policy)

add_executable(test_connection_adaptive test_connection_adaptive.cpp)
target_link_libraries(test_connection_adaptive PRIVATE ultra_core)
add_test(NAME ConnectionAdaptive COMMAND test_connection_adaptive)

# Waveform follow rides the receiver-authority ACK word, which ConnectionAdaptive pins off: its own
# binary, production defaults (no environment pins).
add_executable(test_waveform_follow test_waveform_follow.cpp)
target_link_libraries(test_waveform_follow PRIVATE ultra_core)
add_test(NAME WaveformFollow COMMAND test_waveform_follow)

add_executable(test_connection_call_collision test_connection_call_collision.cpp)
target_link_libraries(test_connection_call_collision PRIVATE ultra_core)
add_test(NAME ConnectionCallCollision COMMAND test_connection_call_collision)

add_executable(test_tnc_lock_order test_tnc_lock_order.cpp)
target_link_libraries(test_tnc_lock_order PRIVATE ultra_core)
add_test(NAME TncLockOrder COMMAND test_tnc_lock_order)
set_tests_properties(TncLockOrder PROPERTIES TIMEOUT 60)

add_executable(test_file_transfer_controller test_file_transfer_controller.cpp)
target_link_libraries(test_file_transfer_controller PRIVATE ultra_core)
add_test(NAME FileTransferController COMMAND test_file_transfer_controller)

# Off-air files and text (INV-OFFAIR-001, 2026-12-07): the one sanitizer the station and the monitor
# share against hostile names, the display escapes every log / terminal / TNC line / GUI pane uses,
# the writer (exclusive, never an overwrite, 0644, quarantined), the executable-type flag, the
# auto-save budget, diagnostics' JSON escape.
add_executable(test_off_air_safety test_off_air_safety.cpp)
target_link_libraries(test_off_air_safety PRIVATE ultra_core)
add_test(NAME OffAirSafety COMMAND test_off_air_safety)

# The station's receive (FileTransferController) and the monitor's interception (MonitorTraffic)
# under hostile FILE_START / FILE_DATA: deterministic directed cases and random streams, memory
# bounded, nothing inflated past its declared size. Not labelled slow: the sanitizer job runs it.
add_executable(test_off_air_fuzz
    test_off_air_fuzz.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/gui/modem/monitor_traffic.cpp
)
target_include_directories(test_off_air_fuzz PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_off_air_fuzz PRIVATE ultra_core)
add_test(NAME OffAirFileFuzz COMMAND test_off_air_fuzz)
set_tests_properties(OffAirFileFuzz PROPERTIES TIMEOUT 300)

add_executable(test_interleaver test_interleaver.cpp)
target_link_libraries(test_interleaver PRIVATE ultra_core)
add_test(NAME Interleaver COMMAND test_interleaver)

add_executable(test_codec_factory test_codec_factory.cpp)
target_link_libraries(test_codec_factory PRIVATE ultra_core)
add_test(NAME CodecFactory COMMAND test_codec_factory)

add_executable(test_soft_combine test_soft_combine.cpp)
target_link_libraries(test_soft_combine PRIVATE ultra_core)
add_test(NAME SoftCombine COMMAND test_soft_combine)

# Multi-codeword LDPC test (file transfer reliability)
add_executable(test_multiblock_ldpc test_multiblock_ldpc.cpp)
target_link_libraries(test_multiblock_ldpc PRIVATE ultra_core)
add_test(NAME MultiblockLDPC COMMAND test_multiblock_ldpc)

# Lift verifier: the production n=648 (Z=27) code encodes valid, girth>=6
# codewords and round-trips through the production encoder/decoder; the codec's
# n=1944 (Z=81) lift (no production caller since 2026-12-04) is checked too.
add_executable(test_ldpc_long_lift test_ldpc_long_lift.cpp)
target_link_libraries(test_ldpc_long_lift PRIVATE ultra_core)
add_test(NAME LongLiftLDPC COMMAND test_ldpc_long_lift)

# Selective Repeat ARQ tests
add_executable(test_selective_repeat test_selective_repeat.cpp)
target_link_libraries(test_selective_repeat PRIVATE ultra_core)
add_test(NAME SelectiveRepeatARQ COMMAND test_selective_repeat)

# L6 round_timing (T1): one DATA round, term by term, on ultra::airtime; the old model's table.
add_executable(test_round_timing test_round_timing.cpp)
target_link_libraries(test_round_timing PRIVATE ultra_core)
add_test(NAME RoundTiming COMMAND test_round_timing)

add_executable(test_selective_repeat_policy test_selective_repeat_policy.cpp)
target_link_libraries(test_selective_repeat_policy PRIVATE ultra_core)
add_test(NAME SelectiveRepeatPolicy COMMAND test_selective_repeat_policy)

# BUG-TONEACK-FABRICATION (F116): fabricated/aliased tone acks must never
# retire undelivered frames (support-constrained 6-bit decode + never-sent guard)
add_executable(test_arq_toneburst_fabrication test_arq_toneburst_fabrication.cpp)
target_link_libraries(test_arq_toneburst_fabrication PRIVATE ultra_core)
add_test(NAME ArqToneburstFabrication COMMAND test_arq_toneburst_fabrication)


# RX-AUTHORITY: receiver-commanded absolute rung loop;
# own binary (env-latched statics)
add_executable(test_rx_authority test_rx_authority.cpp)
target_link_libraries(test_rx_authority PRIVATE ultra_core)
add_test(NAME RxAuthority COMMAND test_rx_authority)

# Comprehensive modem unit tests for LDPC, LLR, and the presynced full chain (noise, known CFO).
add_executable(test_comprehensive_modem test_comprehensive_modem.cpp)
target_link_libraries(test_comprehensive_modem PRIVATE ultra_core)
add_test(NAME ComprehensiveModem COMMAND test_comprehensive_modem)

# RNG consistency test for cross-platform LDPC debugging
add_executable(test_rng test_rng.cpp)
add_test(NAME RNG COMMAND test_rng)

# Protocol v2 frame format tests
add_executable(test_frame_v2 test_frame_v2.cpp)
target_link_libraries(test_frame_v2 PRIVATE ultra_core)
add_test(NAME FrameV2 COMMAND test_frame_v2)

add_executable(test_carrier_ldpc_interleaver test_carrier_ldpc_interleaver.cpp)
target_link_libraries(test_carrier_ldpc_interleaver PRIVATE ultra_core)
add_test(NAME CarrierLDPCInterleaver COMMAND test_carrier_ldpc_interleaver)

add_executable(test_ofdm_carrier_mask_plumbing test_ofdm_carrier_mask_plumbing.cpp)
target_link_libraries(test_ofdm_carrier_mask_plumbing PRIVATE ultra_core)
add_test(NAME OFDMCarrierMaskPlumbing COMMAND test_ofdm_carrier_mask_plumbing)

# Pins encode -> decode -> re-encode -> re-modulate == the original transmitted X,
# bit-exactly, across the whole modulation/rate/interleaver family: a standing guard
# on the TX/RX mapping agreement (interleavers, PRBS pad, CarrierLDPC eligibility,
# pilot rotation). Written for the post-FEC data-aided estimator
# (ULTRA_ITERATIVE_CHEST, deleted 2026-12-04); kept for the mapping guard.
add_executable(test_iterative_chest_remod test_iterative_chest_remod.cpp)
target_link_libraries(test_iterative_chest_remod PRIVATE ultra_core)
add_test(NAME IterativeChestRemod COMMAND test_iterative_chest_remod)

# Current waveform/rate policy and factory coverage
add_executable(test_waveform_policy test_waveform_policy.cpp)
target_link_libraries(test_waveform_policy PRIVATE ultra_core)
add_test(NAME WaveformPolicy COMMAND test_waveform_policy)

add_executable(test_fading_cfar test_fading_cfar.cpp)
target_link_libraries(test_fading_cfar PRIVATE ultra_core)
add_test(NAME FadingCfar COMMAND test_fading_cfar)

# The session's channel class from its frames' evidence (INV-FADING-VERDICT-001): window, span, carry.
add_executable(test_fading_verdict_pool test_fading_verdict_pool.cpp)
target_link_libraries(test_fading_verdict_pool PRIVATE ultra_core)
add_test(NAME FadingVerdictPool COMMAND test_fading_verdict_pool)

# The rung catalog (INV-RUNG-001): every per-rung table it replaced, frozen, against it.
add_executable(test_rung_catalog test_rung_catalog.cpp)
target_link_libraries(test_rung_catalog PRIVATE ultra_core)
add_test(NAME RungCatalog COMMAND test_rung_catalog)

add_executable(test_snr_reading test_snr_reading.cpp)
target_include_directories(test_snr_reading PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_snr_reading PRIVATE ultra_core ota_channel_core)
add_test(NAME SnrReading COMMAND test_snr_reading)

# The link's channel SNR pool (INV-SNR-SCALE-001): linear mean, every frame pooled, the pool judged
# against its range, aged on the connection's tick, cleared per session.
add_executable(test_channel_snr_pool test_channel_snr_pool.cpp)
target_link_libraries(test_channel_snr_pool PRIVATE ultra_core)
add_test(NAME ChannelSnrPool COMMAND test_channel_snr_pool)

add_executable(test_latent_rate_controller test_latent_rate_controller.cpp)
target_link_libraries(test_latent_rate_controller PRIVATE ultra_core)
add_test(NAME LatentRateController COMMAND test_latent_rate_controller)

add_executable(test_evm_rate_selector test_evm_rate_selector.cpp)
target_link_libraries(test_evm_rate_selector PRIVATE ultra_core)
add_test(NAME EvmRateSelector COMMAND test_evm_rate_selector)
# Its cross-constellation checks assume unclipped frames; the clipped carry runs in
# EvmRateSelectorClipped (production peak control: the per-carrier clip carry between rungs).
set_tests_properties(EvmRateSelector PROPERTIES ENVIRONMENT "ULTRA_PEAK_CONTROL=0")
add_test(NAME EvmRateSelectorClipped COMMAND test_evm_rate_selector --clipped)

# CLI loopback (2026-11-10): `ultra ptx` -> `ultra prx` through ModemEngine for every frame type.
if(TARGET ultra)
    add_test(NAME CliLoopback
             COMMAND ${CMAKE_COMMAND} -DULTRA=$<TARGET_FILE:ultra>
                     -DWORK=${CMAKE_CURRENT_BINARY_DIR}/cli_loopback
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/cli_loopback.cmake)
    set_tests_properties(CliLoopback PROPERTIES LABELS "cli" TIMEOUT 600)
endif()

# TX golden (2026-12-10, docs/ARCHITECTURE_PLAN.md N1): every transmission ModemEngine keys, rendered
# twice (determinism) and compared with tests/data/tx_golden_reference.txt - sample counts exactly,
# peak and RMS within float tolerance. The replay corpus checks only the receiver; this pins the
# transmitter. A deliberate TX change regenerates the reference in the same commit:
#   build/tx_golden > tests/data/tx_golden_reference.txt
# A behaviour-neutral TX change must also leave the full manifest (with hashes) identical between
# the two builds on one machine: tools/tx_golden_compare.sh OLD_BIN NEW_BIN.
if(TARGET tx_golden)
    add_test(NAME TxGolden
             COMMAND $<TARGET_FILE:tx_golden> --check ${CMAKE_CURRENT_SOURCE_DIR}/data/tx_golden_reference.txt)
    set_tests_properties(TxGolden PROPERTIES LABELS "tx" TIMEOUT 900)
endif()

# Arbitrary-ratio resampler (2026-11-10): WAV input at any rate, e.g. 12 kHz KiwiSDR audio.
add_executable(test_resampler test_resampler.cpp)
target_link_libraries(test_resampler PRIVATE ultra_core)
add_test(NAME Resampler COMMAND test_resampler)

# Decision-directed EVM model (2026-11-10): closed forms vs the receiver's estimator.
add_executable(test_dd_evm_model test_dd_evm_model.cpp)
target_link_libraries(test_dd_evm_model PRIVATE ultra_core)
add_test(NAME DdEvmModel COMMAND test_dd_evm_model)

# Multi-carrier effective SNR + the BICM mutual-information table it reads (src/ofdm/effective_snr.hpp).
add_executable(test_effective_snr test_effective_snr.cpp)
target_link_libraries(test_effective_snr PRIVATE ultra_core)
add_test(NAME EffectiveSnr COMMAND test_effective_snr)

# Pins CP geometry so prose cannot drift from the arithmetic (2026-07-28: three comments
# claimed MEDIUM@1024 = "256 samples / 5.3ms"; actual is 96 / 2.00 ms).
add_executable(test_cyclic_prefix_geometry test_cyclic_prefix_geometry.cpp)
target_link_libraries(test_cyclic_prefix_geometry PRIVATE ultra_core)
add_test(NAME CyclicPrefixGeometry COMMAND test_cyclic_prefix_geometry)

# Phase 0 (EFFECTIVE_SINR handoff): validates simulator truth H[k,t] against the
# channel model's actual sample-domain filter, and PINS the domain contract (fit
# out one global delay before comparing). Exists because two channel-estimation
# oracles were believed without ever being checked against ground truth.
# Phase 0 acceptance (EFFECTIVE_SINR handoff §9): the AWGN noise-referencing
# convention, measured end to end within 0.25 dB. Every SNR number in the project
# is quoted against this convention.
# Phase 0 (EFFECTIVE_SINR handoff §9): pins the physical/logical carrier ordering,
# the DC gap, and the carrier->Hz mapping. A truth-vs-estimate comparison made in
# the wrong domain looks like a RESULT, not a bug -- that is how two invalid
# channel-estimation oracles survived for months.
# Phase 0 (EFFECTIVE_SINR handoff §9): names the four noise-variance conventions and
# pins their conversions -- including sigma_bin^2 = fft_size * sigma_t^2, which rests
# on the forward FFT being UNNORMALIZED (a third-party property nothing was checking;
# a normalizing FFT would move every noise-referenced quantity by 30.1 dB at N=1024).
add_executable(test_noise_variance_contract test_noise_variance_contract.cpp)
target_link_libraries(test_noise_variance_contract PRIVATE ultra_core)
add_test(NAME NoiseVarianceContract COMMAND test_noise_variance_contract)

add_executable(test_ofdm_carrier_ordering test_ofdm_carrier_ordering.cpp)
target_link_libraries(test_ofdm_carrier_ordering PRIVATE ultra_core)
add_test(NAME OFDMCarrierOrdering COMMAND test_ofdm_carrier_ordering)

# Protects the capture-provenance fix (dbaf028), which shipped without a test. Asserts
# the identity control passes, that the control-first pass is rejected once per frame
# (so it cannot pass for the wrong reason), and that the temporal guard refuses a
# fading channel with live taps.
# Windows cannot run a .sh as a command (BAD_COMMAND): there it runs under Git for Windows' bash,
# found next to git.exe - never a bare `bash`, which on Windows can be the WSL launcher that
# cannot run the MSVC binary. No Git bash: the test is not registered on Windows.
set(_ultra_sh_runner "")
if(WIN32)
    find_package(Git QUIET)
    if(GIT_FOUND)
        get_filename_component(_ultra_git_dir "${GIT_EXECUTABLE}" DIRECTORY)
        find_program(ULTRA_GIT_BASH bash.exe
                     HINTS "${_ultra_git_dir}/../bin" "${_ultra_git_dir}/../../bin" "${_ultra_git_dir}"
                     NO_DEFAULT_PATH)
        if(ULTRA_GIT_BASH)
            set(_ultra_sh_runner "${ULTRA_GIT_BASH}")
        endif()
    endif()
endif()
if(TARGET measure_ack_fer AND (NOT WIN32 OR _ultra_sh_runner))
    add_test(NAME ChestNmseProvenance
             COMMAND ${_ultra_sh_runner} ${CMAKE_CURRENT_SOURCE_DIR}/test_chest_nmse_provenance.sh
                     $<TARGET_FILE:measure_ack_fer>)
    set_tests_properties(ChestNmseProvenance PROPERTIES TIMEOUT 900)
endif()

# Phase 5: link-abstraction primitives. Tests the MATH and the API contracts
# (EESM limits, no-underflow, PER sign, and that an uncalibrated or stale-version
# rung can never be selected) independent of any fitted calibration.
add_executable(test_link_abstraction test_link_abstraction.cpp)
target_link_libraries(test_link_abstraction PRIVATE ultra_core)
add_test(NAME LinkAbstraction COMMAND test_link_abstraction)

add_executable(test_channel_noise_contract test_channel_noise_contract.cpp)
target_link_libraries(test_channel_noise_contract PRIVATE ota_channel_core)
add_test(NAME ChannelNoiseContract COMMAND test_channel_noise_contract)

add_executable(test_channel_truth_h test_channel_truth_h.cpp)
target_link_libraries(test_channel_truth_h PRIVATE ota_channel_core)
add_test(NAME ChannelTruthH COMMAND test_channel_truth_h)


add_executable(test_ofdm_link_adaptation test_ofdm_link_adaptation.cpp)
target_link_libraries(test_ofdm_link_adaptation PRIVATE ultra_core)
add_test(NAME OFDMLinkAdaptation COMMAND test_ofdm_link_adaptation)

add_executable(test_ofdm_pilot_pattern test_ofdm_pilot_pattern.cpp)
target_link_libraries(test_ofdm_pilot_pattern PRIVATE ultra_core)
add_test(NAME OFDMPilotPattern COMMAND test_ofdm_pilot_pattern)

add_executable(test_ofdm_wiener_interpolator test_ofdm_wiener_interpolator.cpp)
target_link_libraries(test_ofdm_wiener_interpolator PRIVATE ultra_core)
add_test(NAME OFDMWienerInterpolator COMMAND test_ofdm_wiener_interpolator)

# Clean baseband loopback for maintained OFDM waveform wrappers. This verifies
# sync detection, training handoff, demodulation, and soft-bit extraction without
# involving ARQ or hardware audio.
# The CFO phase origin of a frame at any stream position (BUG-CFO-PHASE-WRAP-HANG, 2026-12-10): a
# float wrap loop that never ended once the phase passed 2^27 rad. A hang is the failure: TIMEOUT 60.
add_executable(test_ofdm_cfo_phase_origin test_ofdm_cfo_phase_origin.cpp)
target_link_libraries(test_ofdm_cfo_phase_origin PRIVATE ultra_core)
ultra_enable_test_warnings(test_ofdm_cfo_phase_origin.cpp)
add_test(NAME OfdmCfoPhaseOrigin COMMAND test_ofdm_cfo_phase_origin)
set_tests_properties(OfdmCfoPhaseOrigin PROPERTIES TIMEOUT 60)

add_executable(test_waveform_loopback test_waveform_loopback.cpp)
target_link_libraries(test_waveform_loopback PRIVATE ultra_core)
add_test(NAME WaveformLoopback COMMAND test_waveform_loopback)

# Good/Moderate channel discriminator (Doppler coherence) — locks the estimator class:
# separation, sigma ordering, and abstain-until-pooled. Header-only; needs the src/ include.
add_executable(test_frequency_selectivity test_frequency_selectivity.cpp)
target_include_directories(test_frequency_selectivity PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME FrequencySelectivity COMMAND test_frequency_selectivity)

add_executable(test_doppler_coherence_estimator test_doppler_coherence_estimator.cpp)
target_link_libraries(test_doppler_coherence_estimator PRIVATE ultra_core)
target_include_directories(test_doppler_coherence_estimator PRIVATE ${CMAKE_SOURCE_DIR}/src)
add_test(NAME DopplerCoherenceEstimator COMMAND test_doppler_coherence_estimator)

add_executable(test_streaming_config
    test_streaming_config.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_streaming_config PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_config PRIVATE ultra_core ota_channel_core)
add_test(NAME StreamingConfig COMMAND test_streaming_config)

# BUG-BURST-STALE-GEOMETRY (2026-07-28): both defects on the burst group-start path.
add_executable(test_burst_stale_geometry
    test_burst_stale_geometry.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_burst_stale_geometry PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_burst_stale_geometry PRIVATE ultra_core ota_channel_core)
add_test(NAME BurstStaleGeometry COMMAND test_burst_stale_geometry)
# A member found by frame-structure acquisition (the production default) after a lost group head
# is not a standalone frame: it keeps the air gate; the marked tail ends the turn.
add_test(NAME BurstStructureMemberAnchor COMMAND test_burst_stale_geometry --structure-member-only)
# BUG-DESCRIPTOR-CW-UNBOUNDED: a descriptor declaring 255 codewords per frame is refused.
add_test(NAME BurstForgedDescriptor COMMAND test_burst_stale_geometry --forged-descriptor)
set_tests_properties(BurstStructureMemberAnchor PROPERTIES TIMEOUT 120)
# Its trials run the handshake-less receiver's chirp group-start search (selected in main).
set_tests_properties(BurstStaleGeometry PROPERTIES TIMEOUT 180)

add_executable(test_streaming_buffer_policy test_streaming_buffer_policy.cpp)
target_include_directories(test_streaming_buffer_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_buffer_policy PRIVATE ultra_core)
add_test(NAME StreamingBufferPolicy COMMAND test_streaming_buffer_policy)

add_executable(test_streaming_decode_policy test_streaming_decode_policy.cpp)
target_include_directories(test_streaming_decode_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_decode_policy PRIVATE ultra_core)
add_test(NAME StreamingDecodePolicy COMMAND test_streaming_decode_policy)

add_executable(test_streaming_frame_policy test_streaming_frame_policy.cpp)
target_include_directories(test_streaming_frame_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_frame_policy PRIVATE ultra_core)
add_test(NAME StreamingFramePolicy COMMAND test_streaming_frame_policy)

# INV-PING-SPECTRAL-001 (BUG-PING-CLASSIFIER-CRASH): the lock gap reading (the connected MC-DPSK OFDM-anchor test) - its exact
# false-alarm rate on noise with and without an atmospheric crash, level-free, interferer excision,
# the broadband guard, the OFDM LTS-pair test, a receive filter narrower than the chirp.
if(TARGET ultra_modem_engine_tools)
    add_executable(test_ping_gap_spectral test_ping_gap_spectral.cpp)
    target_link_libraries(test_ping_gap_spectral PRIVATE ultra_modem_engine_tools)
    add_test(NAME PingGapSpectral COMMAND test_ping_gap_spectral)
    set_tests_properties(PingGapSpectral PROPERTIES LABELS slow TIMEOUT 600)
endif()

# The airtime model (INV-AIRTIME-001) against ModemEngine's output, sample for sample: every
# wideband and 500 Hz OFDM rung's session bursts, every MC-DPSK rung, the CONNECT, the tone ACK.
if(TARGET ultra_modem_engine_tools)
    add_executable(test_airtime test_airtime.cpp)
    target_link_libraries(test_airtime PRIVATE ultra_modem_engine_tools)
    add_test(NAME Airtime COMMAND test_airtime)
    set_tests_properties(Airtime PROPERTIES LABELS tx TIMEOUT 300)
endif()

# The TX level model (INV-SNR-PAPR-001): its mechanics, and the peak-limited prior against a CONNECT
# and every wideband OFDM rung's burst as ModemEngine renders them.
if(TARGET ultra_modem_engine_tools)
    add_executable(test_tx_level_model test_tx_level_model.cpp)
    target_link_libraries(test_tx_level_model PRIVATE ultra_modem_engine_tools)
    add_test(NAME TxLevelModel COMMAND test_tx_level_model)
    set_tests_properties(TxLevelModel PROPERTIES LABELS tx TIMEOUT 300)
    # The SNR-SANITY test compares a reading with physical readings of its own level
    # (BUG-SNR-SANITY-CROSS-LEVEL): a 16-FSK-F spell, then DQPSK, on one receiver.
    add_executable(test_snr_sanity_levels test_snr_sanity_levels.cpp)
    target_link_libraries(test_snr_sanity_levels PRIVATE ultra_modem_engine_tools)
    add_test(NAME SnrSanityLevels COMMAND test_snr_sanity_levels)
    set_tests_properties(SnrSanityLevels PROPERTIES TIMEOUT 300)
    # Each waveform's SNR reading against a CONNECT's on one channel, through the receiver's own
    # estimators, predicted from the TX level gaps (data clip, crest table). (Until 2026-12-11 the
    # measured table behind readingBelowChannelDb, deleted with R27.)
    add_executable(test_snr_reading_calibration test_snr_reading_calibration.cpp)
    target_link_libraries(test_snr_reading_calibration PRIVATE ultra_modem_engine_tools)
    add_test(NAME SnrReadingCalibration COMMAND test_snr_reading_calibration)
    set_tests_properties(SnrReadingCalibration PROPERTIES LABELS slow TIMEOUT 600)
    # Every delivered frame carries its own fading evidence (INV-FADING-EVIDENCE-001).
    add_executable(test_frame_fading_evidence test_frame_fading_evidence.cpp)
    target_link_libraries(test_frame_fading_evidence PRIVATE ultra_modem_engine_tools)
    add_test(NAME FrameFadingEvidence COMMAND test_frame_fading_evidence)
    set_tests_properties(FrameFadingEvidence PROPERTIES TIMEOUT 300)
    # The receiver's output is one event stream; each event carries its evidence (INV-RX-EVENT-001).
    add_executable(test_rx_event_stream test_rx_event_stream.cpp)
    target_link_libraries(test_rx_event_stream PRIVATE ultra_modem_engine_tools)
    add_test(NAME RxEventStream COMMAND test_rx_event_stream)
    set_tests_properties(RxEventStream PROPERTIES TIMEOUT 300)
    # The replay score's premise (N4, tools/replay_score.py): a decoded frame's bytes hash to what
    # its sender rendered, for v2 control frames and both compact DATA layouts.
    add_executable(test_tx_ledger_hash test_tx_ledger_hash.cpp)
    target_link_libraries(test_tx_ledger_hash PRIVATE ultra_modem_engine_tools)
    add_test(NAME TxLedgerHash COMMAND test_tx_ledger_hash)
    set_tests_properties(TxLedgerHash PROPERTIES TIMEOUT 300)
    # Every SNR the receiver publishes for a frame against the truth: the clean span's in-band
    # power over the added noise's, spans located on the production TX render.
    add_executable(test_snr_truth test_snr_truth.cpp)
    target_link_libraries(test_snr_truth PRIVATE ultra_modem_engine_tools ota_channel_core)
    add_test(NAME SnrTruth COMMAND test_snr_truth)
    set_tests_properties(SnrTruth PROPERTIES LABELS slow TIMEOUT 1200)
    # The same on a linear transmitter: the decoding (data-aided) SNRs judged against the channel.
    add_test(NAME SnrTruthLinearTx COMMAND test_snr_truth)
    set_tests_properties(SnrTruthLinearTx PROPERTIES LABELS slow TIMEOUT 1200
                         ENVIRONMENT "ULTRA_PEAK_CONTROL=0")
    # The same for every OFDM SNR (the LTS meter, the EVM SNR, the per-carrier readings): wideband
    # rungs and 500 Hz, on the production TX and on a linear one.
    add_executable(test_snr_truth_ofdm test_snr_truth_ofdm.cpp)
    target_link_libraries(test_snr_truth_ofdm PRIVATE ultra_modem_engine_tools ota_channel_core)
    add_test(NAME SnrTruthOfdm COMMAND test_snr_truth_ofdm)
    set_tests_properties(SnrTruthOfdm PROPERTIES LABELS slow TIMEOUT 1200)
    add_test(NAME SnrTruthOfdmLinearTx COMMAND test_snr_truth_ofdm)
    set_tests_properties(SnrTruthOfdmLinearTx PROPERTIES LABELS slow TIMEOUT 1200
                         ENVIRONMENT "ULTRA_PEAK_CONTROL=0")
endif()

add_executable(test_streaming_signal_policy test_streaming_signal_policy.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES})
target_include_directories(test_streaming_signal_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_signal_policy PRIVATE ultra_core)
add_test(NAME StreamingSignalPolicy COMMAND test_streaming_signal_policy)

# Phase-D guard: derivePhase() returns the right state across all 4 (COLD/WARM/DEGRADED/RECOVERY).
# sync_controller.cpp lives in ULTRA_STREAMING_DECODER_SOURCES (not ultra_core), so compile
# it directly into the test (it needs only logging from ultra_core; the test passes a null
# waveform, so no IWaveform vtable is referenced).
add_executable(test_sync_controller_phase
    test_sync_controller_phase.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/sync/sync_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/sync/sync_ring_buffer.cpp  # SyncController now owns a SyncRingBuffer (§7 C3 Phase 2)
)
target_include_directories(test_sync_controller_phase PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_sync_controller_phase PRIVATE ultra_core)
add_test(NAME SyncControllerPhase COMMAND test_sync_controller_phase)

add_executable(test_operator_snr test_operator_snr.cpp)
target_include_directories(test_operator_snr PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_operator_snr PRIVATE ultra_core)
add_test(NAME OperatorSnr COMMAND test_operator_snr)

add_executable(test_snr_source_routing test_snr_source_routing.cpp)
target_include_directories(test_snr_source_routing PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_snr_source_routing PRIVATE ultra_core)
add_test(NAME SNRSourceRouting COMMAND test_snr_source_routing)

# Current streaming MC-DPSK encode/decode loopback.
add_executable(test_streaming_mc_dpsk
    test_streaming_mc_dpsk.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_streaming_mc_dpsk PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_mc_dpsk PRIVATE ultra_core ota_channel_core)
add_test(NAME StreamingMCDPSK COMMAND test_streaming_mc_dpsk)

# BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR / BUG-LISTENER-LOCKS-OFDM-CHIRP: the connected MC-DPSK
# decoder's OFDM-anchor verdict on real 16-FSK frames and real OFDM anchors.
add_executable(test_mcdpsk_anchor_verdict
    test_mcdpsk_anchor_verdict.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_mcdpsk_anchor_verdict PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_mcdpsk_anchor_verdict PRIVATE ultra_core ota_channel_core)
# One CTest per part: the three ran 856 s together under coverage on CI against one 900 s guard,
# and timed out on the next run (2026-12-10).
foreach(_part mfsk ofdm decode)
    add_test(NAME McDpskAnchorVerdict_${_part} COMMAND test_mcdpsk_anchor_verdict ${_part})
    set_tests_properties(McDpskAnchorVerdict_${_part} PROPERTIES LABELS slow TIMEOUT 900)
endforeach()

# INV-HANDSHAKE-COMBINE-001: joint 16-FSK demodulation of K copies of the handshake frame
# (bit-identical for one copy; four copies buy >= 4 dB).
# INV-RX-SILENCE-001: MC-DPSK / 16-FSK symbols heard as digital silence (the receiver's own key-down)
# are erasures: exact zeros, no statistic reads them, a frame cut by silence decodes, the DPSK
# reference across silence is lost, the 16-FSK observation marks them for joint combining.
add_executable(test_mcdpsk_digital_silence test_mcdpsk_digital_silence.cpp)
target_include_directories(test_mcdpsk_digital_silence PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_mcdpsk_digital_silence PRIVATE ultra_core)
add_test(NAME McDpskDigitalSilence COMMAND test_mcdpsk_digital_silence)

add_executable(test_mfsk_joint_combining test_mfsk_joint_combining.cpp)
target_include_directories(test_mfsk_joint_combining PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_mfsk_joint_combining PRIVATE ultra_core)
add_test(NAME MfskJointCombining COMMAND test_mfsk_joint_combining)
set_tests_properties(MfskJointCombining PROPERTIES LABELS slow TIMEOUT 600)

# INV-MCDPSK-DATA-COMBINE-001: failed compact MC-DPSK DATA frames matched by content and combined
# (the end-of-turn flag's flip pattern, identity statistic, 16-FSK / DBPSK gain, resend recognition).
add_executable(test_mcdpsk_data_combining test_mcdpsk_data_combining.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/gui/modem/data_frame_combiner.cpp)
target_include_directories(test_mcdpsk_data_combining PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_mcdpsk_data_combining PRIVATE ultra_core)
add_test(NAME McDpskDataCombining COMMAND test_mcdpsk_data_combining)
set_tests_properties(McDpskDataCombining PROPERTIES TIMEOUT 600)

# MC-DPSK sample-clock-offset (ppm) tolerance — proves the differential demod's
# clock/CFO tracking recovers a frame that an untracked fixed symbol grid loses.
add_executable(test_mcdpsk_clock_offset
    test_mcdpsk_clock_offset.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_mcdpsk_clock_offset PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_mcdpsk_clock_offset PRIVATE ultra_core ota_channel_core)
add_test(NAME MCDPSKClockOffset COMMAND test_mcdpsk_clock_offset)

# BUG-MCDPSK-CFO-STEP-INSIDE-PHANTOM-BOUND (INV-CFO-007): a failed MC-DPSK frame is demodulated once
# at its own chirp reading when the tracker clamped it; only a CRC pass adopts the step.
add_executable(test_mcdpsk_cfo_step
    test_mcdpsk_cfo_step.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_mcdpsk_cfo_step PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_mcdpsk_cfo_step PRIVATE ultra_core ota_channel_core)
add_test(NAME MCDPSKCfoStep COMMAND test_mcdpsk_cfo_step)

# MC-DPSK training-SNR estimator calibration: sweeps true AWGN SNR and reports the
# routed mcdpsk_in_band estimate, exposing the high-SNR residual-floor saturation
# (gate for the per-carrier estimator fix). Report-only today.
add_executable(test_mcdpsk_snr_calibration
    test_mcdpsk_snr_calibration.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_mcdpsk_snr_calibration PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_mcdpsk_snr_calibration PRIVATE ultra_core ota_channel_core)
add_test(NAME MCDPSKSnrCalibration COMMAND test_mcdpsk_snr_calibration)

# OFDM in-band SNR estimator calibration (SNRSource::OFDM_BROADBAND, the OFDM
# analog of MCDPSKSnrCalibration): sweeps true AWGN in-band SNR and gates the
# routed ofdm_broadband estimate against injected truth. Tolerance is
# env-overridable (ULTRA_OFDM_SNR_CAL_TOL_DB, default 4.0 dB — absorbs the known
# +2.5-3.2 dB estimator bias; tighten to 1.5 dB once the bias fix lands).
add_executable(test_ofdm_snr_calibration
    test_ofdm_snr_calibration.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_ofdm_snr_calibration PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_ofdm_snr_calibration PRIVATE ultra_core ota_channel_core)
add_test(NAME OFDMSnrCalibration COMMAND test_ofdm_snr_calibration)

add_executable(test_carrier_motion test_carrier_motion.cpp)
target_include_directories(test_carrier_motion PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
add_test(NAME CarrierMotion COMMAND test_carrier_motion)

add_executable(test_wiener_smoothing
    test_wiener_smoothing.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_wiener_smoothing PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_wiener_smoothing PRIVATE ultra_core ota_channel_core)
add_test(NAME WienerSmoothing COMMAND test_wiener_smoothing)
set_tests_properties(WienerSmoothing PROPERTIES LABELS slow TIMEOUT 600)

# The OFDM fading index (INV-OFDM-FADING-INDEX-001): the estimator on synthetic LTS powers, and the
# production receiver reading AWGN under a static TX/IF response as AWGN, ITU Good/Moderate as fading.
add_executable(test_fading_index
    test_fading_index.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_fading_index PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_fading_index PRIVATE ultra_core ota_channel_core)
add_test(NAME FadingIndex COMMAND test_fading_index)
set_tests_properties(FadingIndex PROPERTIES TIMEOUT 600)

add_executable(test_pilot_fading_stats
    test_pilot_fading_stats.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_pilot_fading_stats PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_pilot_fading_stats PRIVATE ultra_core ota_channel_core)
add_test(NAME PilotFadingStats COMMAND test_pilot_fading_stats)
set_tests_properties(PilotFadingStats PROPERTIES TIMEOUT 300)

add_executable(test_fast_handshake
    test_fast_handshake.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_fast_handshake PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_fast_handshake PRIVATE ultra_core ota_channel_core)
add_test(NAME FastHandshake COMMAND test_fast_handshake)
set_tests_properties(FastHandshake PROPERTIES TIMEOUT 300)

add_executable(test_evm_snr_calibration
    test_evm_snr_calibration.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_evm_snr_calibration PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_evm_snr_calibration PRIVATE ultra_core ota_channel_core)
add_test(NAME EVMSnrCalibration COMMAND test_evm_snr_calibration)

# BUG-OFDM-RX-MIRROR-IMAGE: the receiver's per-carrier SNR stays flat in the CFO (the real input's
# mirror image is cancelled in the symbol FFT).
add_executable(test_ofdm_mirror_image
    test_ofdm_mirror_image.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_ofdm_mirror_image PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_ofdm_mirror_image PRIVATE ultra_core ota_channel_core)
add_test(NAME OFDMMirrorImage COMMAND test_ofdm_mirror_image)

# INV-DESC-KNOWN-001: the descriptor's protocol-fixed bits and the receiver's pinned decode.
add_executable(test_descriptor_known_bits
    test_descriptor_known_bits.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_descriptor_known_bits PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_descriptor_known_bits PRIVATE ultra_core ota_channel_core)
add_test(NAME DescriptorKnownBits COMMAND test_descriptor_known_bits)

# Every connected-OFDM control frame type decodes through the production encoder/decoder.
add_executable(test_ofdm_control_frames
    test_ofdm_control_frames.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_ofdm_control_frames PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_ofdm_control_frames PRIVATE ultra_core ota_channel_core)
add_test(NAME OFDMControlFrames COMMAND test_ofdm_control_frames)

# BUG-NB-CHIRP-FALSE-LOCK-FILTERED: the chirp threshold is referenced to the noise in its band.
add_executable(test_chirp_cfar test_chirp_cfar.cpp)
target_include_directories(test_chirp_cfar PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_chirp_cfar PRIVATE ultra_core)
add_test(NAME ChirpCfar COMMAND test_chirp_cfar)

# INV-DESC-WINDOW-001: the descriptor carries the sender's window anchor (codec, decoder, ARQ).
add_executable(test_descriptor_window_anchor
    test_descriptor_window_anchor.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_descriptor_window_anchor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_descriptor_window_anchor PRIVATE ultra_core ota_channel_core)
add_test(NAME DescriptorWindowAnchor COMMAND test_descriptor_window_anchor)

# INV-OFDM-FRAME-001: the compact OFDM DATA frame (codec + a burst through encoder and decoder).
add_executable(test_ofdm_compact_frame
    test_ofdm_compact_frame.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_ofdm_compact_frame PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_ofdm_compact_frame PRIVATE ultra_core ota_channel_core)
add_test(NAME OfdmCompactFrame COMMAND test_ofdm_compact_frame)

# A burst whose descriptor is lost, at the rung the receiver commanded (INV-DESC-RUNG-PRIOR-001).
add_executable(test_descriptorless_rung_prior
    test_descriptorless_rung_prior.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_descriptorless_rung_prior PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_descriptorless_rung_prior PRIVATE ultra_core ota_channel_core)
add_test(NAME DescriptorlessRungPrior COMMAND test_descriptorless_rung_prior)

# The tone-burst ACK's symbol duration, shared by the GUI and the TNC.
add_executable(test_tone_ack_staircase test_tone_ack_staircase.cpp)
target_include_directories(test_tone_ack_staircase PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_tone_ack_staircase PRIVATE ultra_core)
add_test(NAME ToneAckStaircase COMMAND test_tone_ack_staircase)

# TX-burst normalization (PA/ALC gain staging) — self-contained; never used
# SimulatedStation (compiles the modem engine directly), so it survives the
# 2026-05-30 cli_simulator/SimulatedStation retirement.
add_executable(test_hardware_tx_normalization
    test_hardware_tx_normalization.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_hardware_tx_normalization PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_hardware_tx_normalization PRIVATE ultra_core ota_channel_core)
add_test(NAME TxBurstHardwareNormalization COMMAND test_hardware_tx_normalization)
set_tests_properties(TxBurstHardwareNormalization PROPERTIES
    TIMEOUT 90
    LABELS regression)

# Dual-listen at the engine (2026-11-11): a receiver on one wideband waveform delivers what the
# sender sent on the other (docs/DUAL_LISTEN_DESIGN_2026_11_11.md).
add_executable(test_dual_listen_engine
    test_dual_listen_engine.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_dual_listen_engine PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_dual_listen_engine PRIVATE ultra_core ota_channel_core)
add_test(NAME DualListenEngine COMMAND test_dual_listen_engine)
set_tests_properties(DualListenEngine PROPERTIES TIMEOUT 300)

# The bandwidth a station answers on follows each call's chirp (BUG-STICKY-NARROWBAND-DETECTION):
# ModemEngine alone and a StationCore station (ModemEngine + ProtocolEngine), narrowband then
# wideband callers.
add_executable(test_station_tx_thread
    test_station_tx_thread.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_station_tx_thread PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_station_tx_thread PRIVATE ultra_core ota_channel_core)
add_test(NAME StationTxThread COMMAND test_station_tx_thread)
set_tests_properties(StationTxThread PROPERTIES TIMEOUT 120)

add_executable(test_call_bandwidth
    test_call_bandwidth.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_call_bandwidth PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_call_bandwidth PRIVATE ultra_core ota_channel_core)
# One CTest per part: the whole file ran 716-981 s under ASan against its 1200 s guard (300 x 4, the
# sanitizer scaling below; CI 2026-12-08, a runner ~35 % slower than the one before).
foreach(_part audio gain session station retry)
    add_test(NAME CallBandwidth_${_part} COMMAND test_call_bandwidth ${_part})
    set_tests_properties(CallBandwidth_${_part} PROPERTIES TIMEOUT 300)
endforeach()

# The responder's tone CONNECT_ACK on the staircase rung of the CONNECT it answers
# (BUG-CONNECT-ACK-TONE-STALE-STAIRCASE).
add_executable(test_connect_ack_tone_station
    test_connect_ack_tone_station.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_connect_ack_tone_station PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_connect_ack_tone_station PRIVATE ultra_core ota_channel_core)
add_test(NAME ConnectAckToneStation COMMAND test_connect_ack_tone_station)
set_tests_properties(ConnectAckToneStation PROPERTIES TIMEOUT 300)

# INV-RX-SHUTDOWN-001: StationCore ends the receiver before it dies (a delivery in flight finishes,
# none follows), BUG-RX-SINK-SHUTDOWN-UAF.
add_executable(test_station_shutdown
    test_station_shutdown.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_station_shutdown PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_station_shutdown PRIVATE ultra_core ota_channel_core)
add_test(NAME StationShutdown COMMAND test_station_shutdown)
set_tests_properties(StationShutdown PROPERTIES TIMEOUT 300)

# Monitor mode (docs/MONITOR_MODE_DESIGN_2026_12_07.md): the session follower's station actions from
# heard frames (CONNECT / CONNECT_ACK / DISCONNECT / CONNECT_NAK / the link-loss silence bound),
# per-direction session addresses (a compact DATA frame decodes only in its own direction's
# receiver), the bounded event queue that never blocks the receive path, and the monitor station
# following one heard CONNECT.
add_executable(test_monitor_station
    test_monitor_station.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_monitor_station PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_monitor_station PRIVATE ultra_core ota_channel_core)
# One CTest per test: the whole file ran 1121 s under ASan on 2026-12-08 03:58 and timed out at its
# 1200 s guard (300 x 4, the sanitizer scaling below) on the next run, a runner ~35 % slower.
# The tone CONNECT_ACK test is one CTest per arm: its four arms ran 654-918 s together under ASan
# and timed out at 1200 s on a slower runner (CI 2026-12-09).
# The MC-DPSK join is two CTests (the join, the seed-solve CPU bound): together they ran 960 s under
# ASan and timed out at 1200 s on the next run (CI 2026-12-10).
# The seed-solve bound alone then ran 1095 s under ASan and timed out at 1200 s on the next runner
# (CI 2026-12-10): it decodes four MC-DPSK frames and 10 s of silence through a monitor, ~36x slower
# under ASan than in Release (~30 s). The two MC-DPSK join parts keep a 600 s guard (2400 s under
# ASan): still a hang guard, no longer a runner-speed test.
foreach(_part follower queue addresses connect seq joinoff join mcjoin mcbehind ladder noise callbook tone0 tone1 tone2 tone3)
    add_test(NAME MonitorStation_${_part} COMMAND test_monitor_station info ${_part})
    set_tests_properties(MonitorStation_${_part} PROPERTIES TIMEOUT 300)
endforeach()
set_tests_properties(MonitorStation_mcjoin MonitorStation_mcbehind PROPERTIES TIMEOUT 600)

# The callbook (INV-CALLBOOK-001): learned only from a callsign that hashes to its address, an
# ambiguous hash names nobody, the file read back strictly (hostile lines, 100 000 lines), the
# round trip through temp + rename merged with another writer's, eviction, the writer thread, and
# Connection's session callsigns from both ends of a handshake.
add_executable(test_callbook
    test_callbook.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/gui/modem/callbook.cpp
)
target_include_directories(test_callbook PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(test_callbook PRIVATE ultra_core)
add_test(NAME Callbook COMMAND test_callbook)
set_tests_properties(Callbook PROPERTIES TIMEOUT 120)

# Joining mid-QSO, the codec side (INV-MONITOR-SEED-001): turbo extra seeds and the seed solve,
# ofdm_frame::decodeSeedSearch (verified / candidate / pad / v2 layout), and the false accept
# measured on noise, near the waterfall and on another session's frames.
add_executable(test_monitor_join test_monitor_join.cpp)
target_include_directories(test_monitor_join PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_monitor_join PRIVATE ultra_core)
add_test(NAME MonitorJoin COMMAND test_monitor_join)
set_tests_properties(MonitorJoin PROPERTIES TIMEOUT 300)

# Monitor mode front ends: passive reassembly of a heard session's DATA payloads (messages from
# out-of-order and duplicated fragments, a fragment missed for good, joining mid-session,
# OBJECT_RESUME, file progress, binary blocks), and the monitor's thread (MonitorRunner: the
# producer never waits, an overflow is dropped and counted, a stop never joins).
add_executable(test_monitor_traffic
    test_monitor_traffic.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_monitor_traffic PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_monitor_traffic PRIVATE ultra_core ota_channel_core)
add_test(NAME MonitorTraffic COMMAND test_monitor_traffic)
set_tests_properties(MonitorTraffic PROPERTIES TIMEOUT 300)

# The close grace hears calls (BUG-DISCONNECT-GRACE-DEAF-TO-PING, INV-CLOSE-GRACE-CALL-001): a
# StationCore station ends its grace on a CONNECT to it and answers it on the CONNECT's bandwidth,
# still re-acknowledges a repeated DISCONNECT, and ignores a CONNECT to another station.
add_executable(test_close_grace_call
    test_close_grace_call.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_close_grace_call PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_close_grace_call PRIVATE ultra_core ota_channel_core)
add_test(NAME CloseGraceCall COMMAND test_close_grace_call)
set_tests_properties(CloseGraceCall PROPERTIES TIMEOUT 600)

# The GUI main thread reconfiguring a receiving engine while its decode thread runs (the race check
# under ThreadSanitizer; a smoke test otherwise).
add_executable(test_engine_concurrency
    test_engine_concurrency.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_engine_concurrency PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_engine_concurrency PRIVATE ultra_core ota_channel_core)
add_test(NAME EngineConcurrency COMMAND test_engine_concurrency)
set_tests_properties(EngineConcurrency PROPERTIES TIMEOUT 300)

add_executable(test_encoder_rebuild_race
    test_encoder_rebuild_race.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_encoder_rebuild_race PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_encoder_rebuild_race PRIVATE ultra_core ota_channel_core)
add_test(NAME EncoderRebuildRace COMMAND test_encoder_rebuild_race)
set_tests_properties(EncoderRebuildRace PROPERTIES TIMEOUT 300)

add_executable(test_tx_filter_race
    test_tx_filter_race.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_tx_filter_race PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_tx_filter_race PRIVATE ultra_core ota_channel_core)
add_test(NAME TxFilterRace COMMAND test_tx_filter_race)
set_tests_properties(TxFilterRace PROPERTIES TIMEOUT 300)

add_executable(test_reset_feed_race
    test_reset_feed_race.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_reset_feed_race PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_reset_feed_race PRIVATE ultra_core ota_channel_core)
add_test(NAME ResetFeedRace COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRace PROPERTIES TIMEOUT 300)
# The session entered from the feeding thread (a tone CONNECT_ACK's callback inside feedAudio).
add_test(NAME ResetFeedRaceToneAck COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceToneAck PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=toneack")
# The decoder's data-mode getters polled from a third thread (BUG-DECODER-MOD-GETTER-UNLOCKED).
add_test(NAME ResetFeedRaceGetters COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceGetters PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=getters")
# The engine's stored decoder settings re-applied to a running listener (BUG-LISTENER-SETTINGS-CROSS-THREAD).
add_test(NAME ResetFeedRaceListener COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceListener PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=listener")
# The protocol's callbacks re-installed and the waveform followed while both decoders deliver
# (H1, INV-DECODER-CALLBACKS-001: a decoder's callbacks are installed once, before its thread runs).
add_test(NAME ResetFeedRaceCallbacks COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceCallbacks PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=callbacks")
# The RX address filter's callsign changed by the host while the decode thread delivers
# (BUG-FILTER-CALLSIGN-CROSS-THREAD).
add_test(NAME ResetFeedRaceCallsign COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceCallsign PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=callsign")
# The encoder used by the tick's transmit and a session change at once (BUG-ENCODER-CROSS-THREAD).
add_test(NAME ResetFeedRaceEncoder COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceEncoder PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=encoder")
# The decoder's burst group size set from a session thread mid-burst (BUG-BURST-GROUP-SIZE-CROSS-THREAD).
add_test(NAME ResetFeedRaceGroupSize COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceGroupSize PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=groupsize")
# A waveform crossing while the tick keys a queued frame (BUG-TX-PLAN-FIELDS-CROSS-THREAD).
add_test(NAME ResetFeedRaceCrossing COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceCrossing PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=crossing")
# A CONNECT delivered on the decode thread while the session state moves (BUG-ENGINE-SESSION-FLAGS-CROSS-THREAD).
add_test(NAME ResetFeedRaceConnectRx COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceConnectRx PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=connectrx")
# The last decode's time written by the decode thread, read by a keying thread (BUG-RX-COMPLETE-TIME-CROSS-THREAD).
add_test(NAME ResetFeedRaceRxTime COMMAND test_reset_feed_race)
set_tests_properties(ResetFeedRaceRxTime PROPERTIES TIMEOUT 300
    ENVIRONMENT "ULTRA_RESET_FEED_MODE=rxtime")

# BUG-CONNECTED-DATAMODE-OVERTAKEN: the connect pick, set after CONNECTED, is what the receiver runs.
add_executable(test_connected_datamode_order
    test_connected_datamode_order.cpp
    ${ULTRA_MODEM_ENGINE_SOURCES}
)
target_include_directories(test_connected_datamode_order PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_connected_datamode_order PRIVATE ultra_core ota_channel_core)
add_test(NAME ConnectedDataModeOrder COMMAND test_connected_datamode_order)
set_tests_properties(ConnectedDataModeOrder PROPERTIES TIMEOUT 300)

# THE receiver noise floor (INV-NOISE-FLOOR-001) against the in-band power of the audio it learned:
# AWGN and the recorded real-HF noise bed, an SSB filter, the receive level, a transmission.
add_executable(test_noise_floor_calibration test_noise_floor_calibration.cpp)
target_include_directories(test_noise_floor_calibration PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_noise_floor_calibration PRIVATE ultra_core ota_channel_core)
add_test(NAME NoiseFloorCalibration COMMAND test_noise_floor_calibration)
set_tests_properties(NoiseFloorCalibration PROPERTIES
    TIMEOUT 600
    LABELS regression
    # The real-HF noise bed is a tracked recording, found from the source tree.
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# Tone-burst ACK payload + CRC-12 + (15,11) Hamming (PHY_ADAPTATION_DESIGN §15)
add_executable(test_tone_burst_ack_payload test_tone_burst_ack_payload.cpp)
target_link_libraries(test_tone_burst_ack_payload PRIVATE ultra_core)
add_test(NAME ToneBurstAckPayload COMMAND test_tone_burst_ack_payload)
add_executable(test_tone_ack_false_alarm test_tone_ack_false_alarm.cpp)
target_link_libraries(test_tone_ack_false_alarm PRIVATE ultra_core)
add_test(NAME ToneAckFalseAlarm COMMAND test_tone_ack_false_alarm)

# Tone-burst ACK encode/decode round-trip + AWGN cells (§15 step 2)
add_executable(test_tone_burst_ack_roundtrip test_tone_burst_ack_roundtrip.cpp)
target_link_libraries(test_tone_burst_ack_roundtrip PRIVATE ultra_core)
add_test(NAME ToneBurstAckRoundTrip COMMAND test_tone_burst_ack_roundtrip)

# Tone-burst ACK across Watterson Good/Moderate fading (§15 step 3)
add_executable(test_tone_burst_ack_watterson test_tone_burst_ack_watterson.cpp)
target_link_libraries(test_tone_burst_ack_watterson PRIVATE ultra_core ota_channel_core)
add_test(NAME ToneBurstAckWatterson COMMAND test_tone_burst_ack_watterson)

# Tone-burst ACK sliding-window monitor (§15 step 4a)
add_executable(test_tone_burst_ack_monitor test_tone_burst_ack_monitor.cpp)
target_link_libraries(test_tone_burst_ack_monitor PRIVATE ultra_core)
add_test(NAME ToneBurstAckMonitor COMMAND test_tone_burst_ack_monitor)

# StreamingDecoder ↔ tone-burst monitor integration (§15 step 4b + 4c)
add_executable(test_streaming_decoder_tone_burst_monitor
    test_streaming_decoder_tone_burst_monitor.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_streaming_decoder_tone_burst_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(test_streaming_decoder_tone_burst_monitor PRIVATE
    ultra_core ota_channel_core)
add_test(NAME StreamingDecoderToneBurstMonitor
         COMMAND test_streaming_decoder_tone_burst_monitor)

# (DecodeBenchReplay + test_decode_bench_replay retired 2026-05-30 with the
# decode_bench tool — headless WAV-fixture replay superseded by GUI testing.)

if(TARGET ota_simulator)
    add_test(NAME OtasimServeSmoke
        COMMAND test_otasim_serve_smoke $<TARGET_FILE:ota_simulator>)
    set_tests_properties(OtasimServeSmoke PROPERTIES
        TIMEOUT 30
        RUN_SERIAL TRUE
        LABELS regression)

    add_test(NAME UltraGuiOtaClient
        COMMAND test_ultra_gui_ota_client $<TARGET_FILE:ota_simulator>)
    set_tests_properties(UltraGuiOtaClient PROPERTIES
        TIMEOUT 30
        RUN_SERIAL TRUE
        LABELS regression)

    if(TARGET ultra_tnc)
        add_test(NAME UltraTncSimAudio
            COMMAND test_ultra_tnc_sim_audio
                    $<TARGET_FILE:ota_simulator>
                    $<TARGET_FILE:ultra_tnc>)
        set_tests_properties(UltraTncSimAudio PROPERTIES
            # Re-enabled 2026-06-02 — TNC migrated onto ModemEngine (shared with the GUI)
            # and now delivers an 8 KB file CRC-clean over OTASim via burst transport.
            # Its ultra_tnc stations record diagnostics into the build tree, never the operator's
            # Library (BUG-DIAG-SESSION-DIRS-NEVER-PRUNED).
            ENVIRONMENT "ULTRA_DIAGNOSTICS_DIR=${CMAKE_BINARY_DIR}/test_diagnostics/UltraTncSimAudio"
            TIMEOUT 300
            RUN_SERIAL TRUE
            LABELS regression)

        # Two real ultra_tnc stations over OTASim, driven through the command and data ports like
        # a messaging client (tools/tnc_scenario.py, 2026-11-23). This harness found the TNC and
        # short-message bugs of 2026-11-23 (none of them visible to the unit suites). Each test is
        # its own OTASim server and port pair, so they run in parallel; real time, hence "slow".
        find_package(Python3 COMPONENTS Interpreter)
        if(Python3_Interpreter_FOUND)
            foreach(_tnc_case IN ITEMS
                    "Short:short"
                    "Turns:pingpong,both"
                    "Sessions:reconnect,cancel"
                    "Listen:not_listening,commands,simultaneous"
                    "Extensions:extensions"
                    "Console:console"
                    "Monitor:monitor,monitor_file")
                string(REPLACE ":" ";" _tnc_pair "${_tnc_case}")
                list(GET _tnc_pair 0 _tnc_name)
                list(GET _tnc_pair 1 _tnc_scenarios)
                add_test(NAME TncScenario${_tnc_name}
                    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/tnc_scenario.py
                            --scenario ${_tnc_scenarios}
                            --channel awgn --snr-db 10 --seed 42
                            --bin-dir $<TARGET_FILE_DIR:ultra_tnc>
                            --out ${CMAKE_BINARY_DIR}/tnc_scenarios/${_tnc_name})
                set_tests_properties(TncScenario${_tnc_name} PROPERTIES
                    TIMEOUT 900
                    LABELS "regression;slow;tnc_scenario")
            endforeach()
        endif()
    endif()

    # The OTASim scripted-scenario tests (`ota_simulator run --scenario *.json`, behind
    # ULTRA_RUN_SLOW_SCENARIO_TESTS) were removed 2026-11-23: their runner drove the retired
    # SimulatedStation and was deleted with it on 2026-05-30, so they could not run at all. What
    # they covered runs on the production stations now: tools/tnc_scenario.py (two real ultra_tnc
    # over OTASim; the TncScenario* tests below) and tools/gui_qso_scenario.sh.
endif()

ultra_enable_test_warnings(
    test_layers.cpp
    test_fft.cpp
    test_dsp_primitives.cpp
    test_grpc_service_smoke.cpp
    test_otasim_serve_smoke.cpp
    test_ultra_gui_ota_client.cpp
    test_ultra_tnc_sim_audio.cpp
    test_channel_core_rng.cpp
    test_channel_core_models.cpp
    test_real_hf_loop_channel.cpp
    test_channel_core_mixer.cpp
    test_session_context.cpp
    test_session_paths.cpp
    test_session_manager.cpp
    test_session_isolation.cpp
    test_ofdm.cpp
    test_audio_basic.cpp
    test_protocol.cpp
    test_tnc_session.cpp
    test_ultra_tnc_config.cpp
    ../tools/ultra_tnc_config.cpp
    test_ptt_driver.cpp
    ../src/ptt/serial_ptt_driver.cpp
    ../src/ptt/cat_ptt_driver.cpp
    ../src/ptt/ptt_driver_factory.cpp
    test_hamlib_rig_driver.cpp
    ../src/ptt/hamlib_rig_driver.cpp
    ../src/ptt/hamlib_rig_list.cpp
    test_tnc_server.cpp
    test_diagnostics.cpp
    test_replay.cpp
    test_tnc_bridge.cpp
    test_monitor_traffic.cpp
    test_callbook.cpp
    test_connection_policy.cpp
    test_connection_adaptive.cpp
    test_connection_call_collision.cpp
    test_file_transfer_controller.cpp
    test_off_air_safety.cpp
    test_off_air_fuzz.cpp
    test_interleaver.cpp
    test_codec_factory.cpp
    test_soft_combine.cpp
    test_multiblock_ldpc.cpp
    test_selective_repeat.cpp
    test_selective_repeat_policy.cpp
    test_comprehensive_modem.cpp
    test_rng.cpp
    test_frame_v2.cpp
    test_carrier_ldpc_interleaver.cpp
    test_ofdm_carrier_mask_plumbing.cpp
    test_iterative_chest_remod.cpp
    test_waveform_policy.cpp
    test_ofdm_link_adaptation.cpp
    test_waveform_loopback.cpp
    test_streaming_config.cpp
    test_streaming_buffer_policy.cpp
    test_streaming_decode_policy.cpp
    test_burst_stale_geometry.cpp
    test_streaming_frame_policy.cpp
    test_streaming_signal_policy.cpp
    test_sync_controller_phase.cpp
    test_snr_source_routing.cpp
    test_operator_snr.cpp
    test_hardware_tx_normalization.cpp
    test_streaming_mc_dpsk.cpp
    test_channel_snr_calibration.cpp
    test_modem_snr_meter_calibration.cpp
    test_noise_floor_calibration.cpp
)

# Long Monte-Carlo calibration gates (seed ensembles over SNR grids: 8-27 min each in the
# 2026-11-09 CI Debug/ASan runs, minutes in an optimized build). Label "slow": the sanitizer
# job skips them (ctest -LE slow) because their code paths also run, under ASan, in the
# faster MC-DPSK / OFDM / tone-ACK tests; every other job runs them.
set_property(TEST MCDPSKSnrCalibration OFDMSnrCalibration EVMSnrCalibration ToneBurstAckWatterson
    APPEND PROPERTY LABELS slow)
# Engine tests whose decoder runs wall-clock frame timeouts against audio fed faster than real
# time: under the sanitizer's slowdown the deadlines fire before the decode (CI 2026-11-21: "Frame
# timeout after 9143 ms", then a missing frame) - the harness racing the clock, not a memory error.
# Their decode paths run under ASan in the MC-DPSK and OFDM streaming tests.
set_property(TEST DualListenEngine APPEND PROPERTY LABELS slow)

# Hang guards scale with sanitizer instrumentation. The explicit TIMEOUTs above were sized on
# optimized or plain Debug runs; ASan/UBSan runs the DSP tests 20-45x slower than the optimized
# build (BurstStaleGeometry: 4 s Release, 177-180 s ASan against its 180 s guard, 2026-11-09).
if(CMAKE_CXX_FLAGS MATCHES "-fsanitize=")
    get_property(_ultra_tests DIRECTORY PROPERTY TESTS)
    foreach(_ultra_test IN LISTS _ultra_tests)
        get_test_property(${_ultra_test} TIMEOUT _ultra_timeout)
        if(_ultra_timeout)
            math(EXPR _ultra_timeout "${_ultra_timeout} * 4")
            set_tests_properties(${_ultra_test} PROPERTIES TIMEOUT ${_ultra_timeout})
        endif()
    endforeach()
endif()

# Peak control (2026-11-21, docs/PEAK_CONTROL_DESIGN_2026_11_21.md): derived headroom, cross-rung
# threshold carry, and the clipper on a production burst.
add_executable(test_peak_control
    test_peak_control.cpp
    ../src/gui/modem/modem_engine.cpp
    ../src/gui/modem/modem_rx.cpp
    ../src/gui/modem/modem_rx_decode.cpp
    ../src/gui/modem/modem_mode.cpp
    ../src/gui/modem/modem_dual_listen.cpp
    ../src/gui/modem/modem_carrier_sense.cpp
    ${ULTRA_STREAMING_DECODER_SOURCES}
    ../src/gui/modem/streaming_encoder.cpp
)
target_include_directories(test_peak_control PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools
)
target_link_libraries(test_peak_control PRIVATE ultra_core ota_channel_core)
add_test(NAME PeakControl COMMAND test_peak_control)

# INV-OFDM-LTS-CREST-001 / INV-TX-LTS-UNCLIPPED-001: the LTS's designed crest on the modulator's
# output, and the same unclipped pair through peak control at every headroom.
add_executable(test_lts_crest test_lts_crest.cpp)
target_include_directories(test_lts_crest PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_lts_crest PRIVATE ultra_core)
add_test(NAME LtsCrest COMMAND test_lts_crest)

# Link-control TX plan (docs/LINK_STATE_MACHINE_DESIGN_2026_11_24.md slice 1): every rule's positive
# case and the conditions that must keep it off.
add_executable(test_link_control_plan test_link_control_plan.cpp)
target_include_directories(test_link_control_plan PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_link_control_plan PRIVATE ultra_core)
add_test(NAME LinkControlPlan COMMAND test_link_control_plan)

# Waveform agreement state (state machine slice 3): crossing probation and the receiver's command.
add_executable(test_waveform_agreement test_waveform_agreement.cpp)
target_include_directories(test_waveform_agreement PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_waveform_agreement PRIVATE ultra_core)
add_test(NAME WaveformAgreement COMMAND test_waveform_agreement)

# Half-duplex data-turn state (state machine slice 4).
add_executable(test_data_turn test_data_turn.cpp)
target_include_directories(test_data_turn PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(test_data_turn PRIVATE ultra_core)
add_test(NAME DataTurn COMMAND test_data_turn)

# N5: every ULTRA_* switch the product reads has a row in include/ultra/env_registry.hpp, and every
# row is still read.
add_executable(test_env_registry test_env_registry.cpp)
target_include_directories(test_env_registry PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_compile_definitions(test_env_registry PRIVATE ULTRA_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME EnvRegistry COMMAND test_env_registry)

# N2: the protocol-engine trace format (record round trips, writer thread, DATA redaction).
add_executable(test_engine_trace test_engine_trace.cpp)
target_include_directories(test_engine_trace PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_engine_trace PRIVATE ultra_core)
add_test(NAME EngineTrace COMMAND test_engine_trace)

add_executable(test_engine_trace_replay test_engine_trace_replay.cpp)
target_include_directories(test_engine_trace_replay PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_engine_trace_replay PRIVATE ultra_core)
target_compile_definitions(test_engine_trace_replay PRIVATE ULTRA_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME EngineTraceReplay COMMAND test_engine_trace_replay)
# Recorded GUI-gate sessions (tools/gui_qso_scenario.sh --engine-trace) replay record for record:
# a change to the protocol engine's behaviour shows up as the first record it moves.
file(GLOB ULTRA_ENGINE_TRACE_FIXTURES ${CMAKE_SOURCE_DIR}/tests/fixtures/engine_trace/*.uetr)
foreach(fixture ${ULTRA_ENGINE_TRACE_FIXTURES})
    get_filename_component(fixture_name ${fixture} NAME_WE)
    add_test(NAME EngineTraceFixture_${fixture_name} COMMAND test_engine_trace_replay ${fixture})
endforeach()

# L7 slice 1: each recorded session's rate and waveform decisions, pinned (tests/data/l7_decisions/).
add_executable(test_l7_decisions test_l7_decisions.cpp)
target_include_directories(test_l7_decisions PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_l7_decisions PRIVATE ultra_core)
add_test(NAME L7Decisions COMMAND test_l7_decisions)
foreach(fixture ${ULTRA_ENGINE_TRACE_FIXTURES})
    get_filename_component(fixture_name ${fixture} NAME_WE)
    add_test(NAME L7Decisions_${fixture_name}
             COMMAND test_l7_decisions ${fixture} ${CMAKE_SOURCE_DIR}/tests/data/l7_decisions/${fixture_name}.txt)
endforeach()
# L7 shadow design D1: what the receiver knew at each tone ACK (tests/data/l7_observations/).
add_executable(test_l7_observations test_l7_observations.cpp)
target_include_directories(test_l7_observations PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_l7_observations PRIVATE ultra_core)
foreach(fixture ${ULTRA_ENGINE_TRACE_FIXTURES})
    get_filename_component(fixture_name ${fixture} NAME_WE)
    add_test(NAME L7Observations_${fixture_name}
             COMMAND test_l7_observations ${fixture}
                     ${CMAKE_SOURCE_DIR}/tests/data/l7_decisions/${fixture_name}.txt
                     ${CMAKE_SOURCE_DIR}/tests/data/l7_observations/${fixture_name}.txt)
endforeach()
# L7 shadow design D2: production's OFDM rung decision re-run on the observations (tests/data/l7_mirror/).
add_executable(test_l7_mirror test_l7_mirror.cpp)
target_include_directories(test_l7_mirror PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_l7_mirror PRIVATE ultra_core)
foreach(fixture ${ULTRA_ENGINE_TRACE_FIXTURES})
    get_filename_component(fixture_name ${fixture} NAME_WE)
    add_test(NAME L7Mirror_${fixture_name}
             COMMAND test_l7_mirror ${fixture} ${CMAKE_SOURCE_DIR}/tests/data/l7_mirror/${fixture_name}.txt)
endforeach()

# Layer 8 CallSetup on its own: the accept table and each call lifetime (src/protocol/call_setup.hpp).
add_executable(test_call_setup test_call_setup.cpp)
target_include_directories(test_call_setup PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_call_setup PRIVATE ultra_core)
add_test(NAME CallSetup COMMAND test_call_setup)

# N3: two protocol engines over a frame channel (airtime, half-duplex, VOX, loss), each scenario's
# event trace pinned against tests/fixtures/protocol_trace/ (tests/protocol_harness.hpp).
add_executable(test_protocol_harness test_protocol_harness.cpp)
target_include_directories(test_protocol_harness PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_protocol_harness PRIVATE ultra_core)
target_compile_definitions(test_protocol_harness PRIVATE ULTRA_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME ProtocolHarness COMMAND test_protocol_harness)
