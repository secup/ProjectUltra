#include "protocol/engine_trace_replay.hpp"

#include "protocol/engine_trace_codec.hpp"
#include "protocol/protocol_engine.hpp"

#include "ultra/env_registry.hpp"

#include <chrono>
#include <cstdlib>
#include <sstream>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <system_error>

namespace ultra {
namespace protocol {
namespace trace {

namespace {

namespace fs = std::filesystem;
using ToneAckPayload = waveform::tone_burst_ack::ToneBurstAckPayload;

std::string describe(uint64_t t_ms, Kind kind, size_t body_size) {
    return std::string(kindName(kind)) + " at " + std::to_string(t_ms) + " ms (" +
           std::to_string(body_size) + " bytes)";
}

class Replayer {
public:
    explicit Replayer(const std::vector<Record>& records) : rec_(records) {}
    ~Replayer() {
        engine_.reset();
        std::error_code ec;
        if (!temp_dir_.empty()) fs::remove_all(temp_dir_, ec);
    }

    ReplayResult run() {
        ReplayResult result;
        result.records = rec_.size();
        if (rec_.size() < 2 || rec_[0].kind != Kind::Environment || rec_[1].kind != Kind::ConfigSet) {
            fail("a trace starts with its Environment and EngineConfig records");
        } else {
            BodyReader r(rec_[1].body);
            if (static_cast<ConfigKey>(r.u8()) != ConfigKey::EngineConfig) {
                fail("the second record is not the EngineConfig");
            } else {
                const ConnectionConfig config = decodeConnectionConfig(r);
                engine_ = std::make_unique<ProtocolEngine>(config);
                engine_->setSteadyClock([this] {
                    const Record* q = lookAhead(Kind::QuerySteadyClock);
                    const uint64_t ns = q ? BodyReader(q->body).u64() : 0;
                    return std::chrono::steady_clock::time_point(
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::nanoseconds(ns)));
                });
                engine_->setLockFreeInputSources(
                    [this] {
                        const Record* q = lookAhead(Kind::QueryTxPaprOffset);
                        return q ? BodyReader(q->body).f32() : 0.0f;
                    },
                    [this] {
                        const Record* q = lookAhead(Kind::QueryIdLeadUnsent);
                        return q ? BodyReader(q->body).boolean() : false;
                    });
                tap_ = std::make_shared<EngineTap>(
                    [this](uint64_t t_ms, Kind kind, const Bytes& body) { onEmitted(t_ms, kind, body); });
                engine_->attachTrace(tap_);
                while (!failed_ && pos_ < rec_.size()) {
                    const size_t at = pos_;
                    const Record& record = rec_[at];
                    if (isOutput(record.kind) || isQuery(record.kind)) {
                        fail("the recording's " + describe(record.t_ms, record.kind, record.body.size()) +
                             " was not produced by the replay");
                        break;
                    }
                    apply(record);
                    tap_->flush();
                    if (!failed_ && pos_ == at) {
                        fail("the input " + describe(record.t_ms, record.kind, record.body.size()) +
                             " was not re-recorded by the replay");
                    }
                }
            }
        }
        result.matched = pos_;
        result.outputs = outputs_;
        result.environment_differs = env_differs_;
        result.divergence = divergence_;
        result.ok = !failed_ && pos_ == rec_.size();
        return result;
    }

private:
    void fail(std::string why) {
        if (failed_) return;
        failed_ = true;
        divergence_ = "record " + std::to_string(pos_) + ": " + std::move(why);
    }

    // Every record the replay engine emits must be the recording's next one.
    void onEmitted(uint64_t t_ms, Kind kind, const Bytes& body) {
        if (failed_) return;
        if (pos_ >= rec_.size()) {
            fail("the replay produced " + describe(t_ms, kind, body.size()) +
                 " past the end of the recording");
            return;
        }
        const Record& want = rec_[pos_];
        if (kind == Kind::Environment && want.kind == Kind::Environment) {
            env_differs_ = body != want.body;
            ++pos_;
            return;
        }
        if (kind != want.kind) {
            fail("the replay produced " + describe(t_ms, kind, body.size()) + " where the recording has " +
                 describe(want.t_ms, want.kind, want.body.size()));
            return;
        }
        if (t_ms != want.t_ms) {
            fail(std::string(kindName(kind)) + " at " + std::to_string(t_ms) +
                 " ms in the replay, " + std::to_string(want.t_ms) + " ms in the recording");
            return;
        }
        if (!isContentOutput(kind) && body != want.body) {
            fail(std::string(kindName(kind)) + " at " + std::to_string(t_ms) +
                 " ms differs from the recording's");
            return;
        }
        if (isOutput(kind)) ++outputs_;
        ++pos_;
    }

    // The recorded record a provider (or a callback that answers) is about to be recorded against:
    // the next one, past a tick run the tap has not flushed yet.
    const Record* lookAhead(Kind kind) const {
        size_t i = pos_;
        if (i < rec_.size() && rec_[i].kind == Kind::Tick) ++i;
        return (i < rec_.size() && rec_[i].kind == kind) ? &rec_[i] : nullptr;
    }

    fs::path tempDir() {
        if (temp_dir_.empty()) {
            std::random_device rd;
            temp_dir_ = fs::temp_directory_path() /
                        ("ultra_trace_replay_" + std::to_string(rd()) + std::to_string(rd()));
            std::error_code ec;
            fs::create_directories(temp_dir_, ec);
        }
        return temp_dir_;
    }

    // Stand-ins for what the operator sent: incompressible, as large as the recorded object.
    Bytes standIn(size_t n) {
        Bytes out(n);
        for (auto& b : out) b = static_cast<uint8_t>(rng_() & 0xFF);
        return out;
    }

    void installSlot(Kind slot, bool installed) {
        ProtocolEngine& e = *engine_;
        switch (slot) {
            case Kind::OutStationId:
                e.setStationIdCallback(installed ? Connection::StationIdCallback([](const std::string&) {})
                                                 : nullptr);
                return;
            case Kind::OutStationIdLead:
                e.setStationIdLeadCallback(
                    installed ? Connection::StationIdLeadCallback([this](const Bytes&) -> uint32_t {
                        const Record* r = lookAhead(Kind::OutStationIdLead);
                        if (!r) return 0;
                        BodyReader b(r->body);
                        (void)b.bytes();
                        return b.u32();
                    })
                              : nullptr);
                return;
            case Kind::OutConnectAckTone:
                e.setTransmitConnectAckToneCallback(
                    installed ? Connection::TransmitConnectAckToneCallback(
                                    [this](const ToneAckPayload&, uint16_t, uint32_t, uint32_t, bool) {
                                        const Record* r = lookAhead(Kind::OutConnectAckTone);
                                        if (!r) return false;
                                        BodyReader b(r->body);
                                        (void)decodeTonePayload(b);
                                        (void)b.u16();
                                        (void)b.u32();
                                        (void)b.u32();
                                        (void)b.boolean();
                                        return b.boolean();
                                    })
                              : nullptr);
                return;
            case Kind::OutExpectConnectAckTone:
                e.setExpectConnectAckToneCallback(
                    installed ? Connection::ExpectConnectAckToneCallback([](uint16_t, uint32_t, bool) {})
                              : nullptr);
                return;
            case Kind::OutFileProgress:
                e.setFileProgressCallback(installed ? Connection::FileProgressCallback(
                                                          [](const FileTransferProgress&) {})
                                                    : nullptr);
                return;
            case Kind::OutContentFile:
                e.setFileReceivedCallback(installed ? Connection::FileReceivedCallback(
                                                          [](const std::string&, bool, const std::string&) {})
                                                    : nullptr);
                return;
            case Kind::OutFileSent:
                e.setFileSentCallback(installed ? Connection::FileSentCallback(
                                                      [](bool, const std::string&) {})
                                                : nullptr);
                return;
            case Kind::OutModeNegotiated:
                e.setModeNegotiatedCallback(installed ? Connection::ModeNegotiatedCallback([](WaveformMode) {})
                                                      : nullptr);
                return;
            case Kind::OutConnectWaveform:
                e.setConnectWaveformChangedCallback(
                    installed ? Connection::ConnectWaveformChangedCallback([](WaveformMode) {}) : nullptr);
                return;
            case Kind::OutPhyMaskV1:
                e.setPhyMaskV1NegotiatedCallback(
                    installed ? Connection::PhyMaskV1NegotiatedCallback([](bool) {}) : nullptr);
                return;
            case Kind::OutHandshakeConfirmed:
                e.setHandshakeConfirmedCallback(
                    installed ? Connection::HandshakeConfirmedCallback([] {}) : nullptr);
                return;
            case Kind::OutWaveformCrossing:
                e.setWaveformCrossingCallback(
                    installed ? Connection::WaveformCrossingCallback(
                                    [](WaveformMode, Modulation, CodeRate, int, int, int) {})
                              : nullptr);
                return;
            case Kind::OutRobustControlOnce:
                e.setRobustControlOnceCallback(installed ? std::function<void(Modulation)>([](Modulation) {})
                                                         : nullptr);
                return;
            case Kind::OutLightControlOnce:
                e.setLightControlOnceCallback(installed ? std::function<void()>([] {}) : nullptr);
                return;
            case Kind::OutPeerTxRelease:
                e.setPeerTxReleaseCallback(installed ? std::function<void(uint32_t)>([](uint32_t) {})
                                                     : nullptr);
                return;
            case Kind::OutSessionAddresses:
                e.setSessionAddressesCallback(
                    installed ? Connection::SessionAddressesCallback([](uint32_t, uint32_t) {}) : nullptr);
                return;
            case Kind::OutSessionCallsigns:
                e.setSessionCallsignsCallback(
                    installed ? Connection::SessionCallsignsCallback(
                                    [](const std::string&, uint32_t, const std::string&, uint32_t) {})
                              : nullptr);
                return;
            case Kind::OutRxRungPrior:
                e.setRxRungPriorCallback(installed ? Connection::RxRungPriorCallback(
                                                         [](bool, Modulation, CodeRate, int) {})
                                                   : nullptr);
                return;
            case Kind::OutDataModeChanged:
                e.setDataModeChangedCallback(
                    installed ? Connection::DataModeChangedCallback(
                                    [](Modulation, CodeRate, int, float, float, int, int, bool) {})
                              : nullptr);
                return;
            case Kind::OutBurst:
                e.setTransmitBurstCallback(installed ? Connection::TransmitBurstCallback(
                                                           [](const std::vector<Bytes>&, uint16_t, uint8_t) {})
                                                     : nullptr);
                return;
            case Kind::OutOutboundCallStart:
                e.setOutboundCallStartCallback(installed ? Connection::OutboundCallStartCallback([] {})
                                                         : nullptr);
                return;
            case Kind::OutToneAck:
                e.setTransmitToneBurstAckCallback(
                    installed ? Connection::TransmitToneBurstAckCallback([](const ToneAckPayload&, bool) {})
                              : Connection::TransmitToneBurstAckCallback{});
                return;
            case Kind::OutArmToneAckMonitor:
                e.setArmToneBurstAckMonitorCallback(
                    installed ? Connection::ArmToneBurstAckMonitorCallback([](uint32_t) {}) : nullptr);
                return;
            case Kind::OutDriveAdvisory:
                e.setDriveAdvisoryCallback(
                    installed ? Connection::DriveAdvisoryCallback([](uint8_t, uint8_t) {}) : nullptr);
                return;
            case Kind::OutDataTurnAcquired:
                e.setDataTurnAcquiredCallback(
                    installed ? Connection::DataTurnAcquiredCallback([] {}) : nullptr);
                return;
            case Kind::OutFullAnchorExpected:
                e.setFullOFDMAnchorExpectedCallback(
                    installed ? Connection::FullOFDMAnchorExpectedCallback([] {}) : nullptr);
                return;
            case Kind::QueryTxActive:
                e.setTxActiveProvider(installed ? std::function<bool()>([this] {
                    const Record* r = lookAhead(Kind::QueryTxActive);
                    return r ? BodyReader(r->body).boolean() : false;
                })
                                                : nullptr);
                return;
            case Kind::QueryChannelBusy:
                e.setChannelBusyQuery(installed ? std::function<bool()>([this] {
                    const Record* r = lookAhead(Kind::QueryChannelBusy);
                    return r ? BodyReader(r->body).boolean() : false;
                })
                                                : nullptr);
                return;
            case Kind::QueryRxActivity:
                e.setRxActivityQuery(installed ? std::function<bool(uint32_t)>([this](uint32_t) {
                    const Record* r = lookAhead(Kind::QueryRxActivity);
                    if (!r) return false;
                    BodyReader b(r->body);
                    (void)b.u32();
                    return b.boolean();
                })
                                               : nullptr);
                return;
            default:
                fail(std::string("a CallbackInstalled record names an unknown slot ") +
                     kindName(slot));
                return;
        }
    }

    void applyConfig(BodyReader& r) {
        ProtocolEngine& e = *engine_;
        switch (static_cast<ConfigKey>(r.u8())) {
            case ConfigKey::LocalCallsign: e.setLocalCallsign(r.str()); return;
            case ConfigKey::AutoAccept: e.setAutoAccept(r.boolean()); return;
            case ConfigKey::AnswerCalls: e.setAnswerCalls(r.boolean()); return;
            case ConfigKey::PreferredMode: e.setPreferredMode(static_cast<WaveformMode>(r.u8())); return;
            case ConfigKey::ModeCapabilities: e.setModeCapabilities(r.u8()); return;
            case ConfigKey::NarrowbandOverride:
                e.setNarrowbandOverride(static_cast<WaveformMode>(r.u8()));
                return;
            case ConfigKey::ForcedModulation: e.setForcedModulation(static_cast<Modulation>(r.u8())); return;
            case ConfigKey::ForcedCodeRate: e.setForcedCodeRate(static_cast<CodeRate>(r.u8())); return;
            case ConfigKey::SoftCombiningHarq: e.setSoftCombiningHARQ(r.boolean()); return;
            case ConfigKey::InitialConnectWaveform:
                e.setInitialConnectWaveform(static_cast<WaveformMode>(r.u8()));
                return;
            case ConfigKey::OwnTxReleaseMs: e.setOwnTxReleaseMs(r.u32()); return;
            case ConfigKey::HalfDuplexInteractive: e.setHalfDuplexInteractive(r.boolean()); return;
            case ConfigKey::TxPaprOffsetDb: e.setTxPaprOffsetDb(r.f32()); return;
            case ConfigKey::ReceiveDirectory: e.setReceiveDirectory(tempDir().string()); return;
            case ConfigKey::EngineConfig: fail("a second EngineConfig record"); return;
        }
        fail("a ConfigSet record names an unknown setting");
    }

    void apply(const Record& record) {
        ProtocolEngine& e = *engine_;
        BodyReader r(record.body);
        switch (record.kind) {
            case Kind::ConfigSet: applyConfig(r); break;
            case Kind::CallbackInstalled: {
                const auto slot = static_cast<Kind>(r.u16());
                installSlot(slot, r.boolean());
                break;
            }
            case Kind::Tick: {
                std::vector<uint32_t> run;
                if (!decodeTickRun(record.body, run)) {
                    fail("a Tick record that does not decode");
                    return;
                }
                for (uint32_t elapsed : run) {
                    if (failed_) break;
                    e.tick(elapsed);
                }
                return;
            }
            case Kind::Connect: (void)e.connect(r.str()); break;
            case Kind::AcceptCall: (void)e.acceptCall(); break;
            case Kind::RejectCall: (void)e.rejectCall(); break;
            case Kind::DropParkedCall: e.dropParkedCall(); break;
            case Kind::Disconnect: e.disconnect(); break;
            case Kind::Abort: e.abort(); break;
            case Kind::AbortTxNow: e.abortTxNow(); break;
            case Kind::SendTextMessage: {
                const Bytes b = standIn(r.u32());
                std::string text(b.size(), 'a');
                for (size_t i = 0; i < b.size(); ++i) text[i] = static_cast<char>('!' + b[i] % 94);
                (void)e.sendMessage(text);
                break;
            }
            case Kind::SendBinary: (void)e.sendBinary(standIn(r.u32())); break;
            case Kind::SendFile: {
                const uint32_t size = r.u32();
                const uint16_t name_len = r.u16();
                const fs::path path = tempDir() / std::string(std::max<uint16_t>(name_len, 1), 'f');
                const Bytes content = standIn(size);
                std::ofstream(path, std::ios::binary)
                    .write(reinterpret_cast<const char*>(content.data()),
                           static_cast<std::streamsize>(content.size()));
                (void)e.sendFile(path.string());
                break;
            }
            case Kind::CancelFile: e.cancelFileTransfer(); break;
            case Kind::Reset: e.reset(); break;
            case Kind::ResetStats: e.resetStats(); break;
            case Kind::EndCloseGrace: (void)e.endCloseGraceForCall(r.u32()); break;
            case Kind::StationIdLeadUnsent: e.noteStationIdLeadUnsent(); break;
            case Kind::RxData: {
                const Bytes data = r.bytes();
                e.onRxData(data, r.boolean());
                break;
            }
            case Kind::DataSyncAccepted: e.onAcceptedOFDMDataSync(r.f32()); break;
            case Kind::BurstGroup: {
                const BurstGroupObs g = BurstGroupObs::decode(r);
                e.onBurstGroupReceived(g.group_seq, g.frames, g.all_ok, g.quality, g.frame_mask,
                                       g.group_size, g.geometry_proven);
                break;
            }
            case Kind::AnchoredNoGroup: e.onAnchoredBurstNoGroup(r.boolean()); break;
            case Kind::BurstOutcomeUnknown: e.onBurstOutcomeUnknown(); break;
            case Kind::FrameEvms: {
                const auto evms = decodeFloats(r);
                const auto carriers = decodeCarrierReadings(r);
                e.setBurstFrameEvms(evms, carriers);
                break;
            }
            case Kind::FrameTemporalCvs: e.setBurstFrameTemporalCvs(decodeFloats(r)); break;
            case Kind::DescriptorModeChange: {
                const auto mod = static_cast<Modulation>(r.u8());
                const auto rate = static_cast<CodeRate>(r.u8());
                e.onDescriptorModeChange(mod, rate, r.i32());
                break;
            }
            case Kind::ToneAckDetection: (void)e.onToneBurstAck(decodeToneDetection(r)); break;
            case Kind::ToneAckCandidate: (void)e.isToneBurstAckCandidatePlausible(decodeTonePayload(r)); break;
            case Kind::MeasuredSnr: {
                const float snr = r.f32();
                const auto source = static_cast<SNRSource>(r.u8());
                e.setMeasuredSNR(snr, source, r.boolean());
                break;
            }
            case Kind::PhysicalStats: {
                const float mean = r.f32();
                const float spread = r.f32();
                e.setPhysicalChannelStats(mean, spread, r.u32());
                break;
            }
            case Kind::McDpskModulation: e.noteRxMcDpskModulation(static_cast<Modulation>(r.u8())); break;
            case Kind::McDpskGeometry: e.noteRxMcDpskGeometry(r.i32()); break;
            case Kind::WindowAnchor: {
                const uint8_t epoch = r.u8();
                e.noteBurstWindowAnchor(epoch, r.u16());
                break;
            }
            case Kind::McDpskFrameLost: e.noteRxMcDpskFrameLost(r.i32()); break;
            case Kind::McDpskTailLost: e.onMcDpskBurstTailLost(r.i32()); break;
            case Kind::RxWaveform: e.noteRxWaveform(static_cast<WaveformMode>(r.u8())); break;
            case Kind::RxFrameMcDpsk: {
                const bool mcdpsk = r.boolean();
                e.noteRxFrameMcDpsk(mcdpsk, static_cast<Modulation>(r.u8()));
                break;
            }
            case Kind::McDpskMargin: e.noteRxMcDpskMargin(r.boolean()); break;
            case Kind::ChannelQuality: {
                const ChannelQualityObs o = ChannelQualityObs::decode(r);
                e.setChannelQuality(o.snr_db, o.fading_index, o.source, o.data_aided, o.physical_db);
                break;
            }
            case Kind::ChannelSnr: {
                const ChannelSnrObs o = ChannelSnrObs::decode(r);
                e.addChannelSnr(o.channel, o.level);
                break;
            }
            case Kind::ChannelCoherence: {
                const float score = r.f32();
                const float doppler = r.f32();
                e.setChannelCoherence(score, doppler, r.boolean());
                break;
            }
            case Kind::RxLevelVerdict: {
                const int32_t verdict = r.i32();
                e.setRxLevelVerdict(verdict, r.u32());
                break;
            }
            case Kind::BurstChannelMeasured: e.noteBurstChannelMeasured(); break;
            case Kind::InboundCallBandwidth: {
                const Bytes frame = r.bytes();
                e.noteInboundCallBandwidth(frame, r.boolean());
                break;
            }
            default:
                fail(std::string("the recording's ") + kindName(record.kind) +
                     " is not an input the replay can apply");
                return;
        }
        if (!r.ok()) fail(std::string("the recording's ") + kindName(record.kind) + " record is cut short");
    }

    const std::vector<Record>& rec_;
    size_t pos_ = 0;
    size_t outputs_ = 0;
    bool failed_ = false;
    bool env_differs_ = false;
    std::string divergence_;
    std::unique_ptr<ProtocolEngine> engine_;
    std::shared_ptr<EngineTap> tap_;
    fs::path temp_dir_;
    std::mt19937 rng_{0x5eedu};
};

}  // namespace

static void setEnv(const std::string& name, const char* value) {
#ifdef _WIN32
    _putenv_s(name.c_str(), value ? value : "");
#else
    if (value) setenv(name.c_str(), value, 1); else unsetenv(name.c_str());
#endif
}

std::string applyRecordedEnvironment(const std::vector<Record>& records) {
    if (records.empty() || records[0].kind != Kind::Environment) return {};
    BodyReader r(records[0].body);
    const std::string line = r.str();
    for (const auto& sw : env::kEnvSwitches) {
        if (sw.cls != env::EnvClass::Path) setEnv(sw.name, nullptr);  // paths: not recorded
    }
    std::istringstream words(line);
    std::string word;
    while (words >> word) {
        const size_t eq = word.find('=');
        if (eq == std::string::npos) continue;
        const std::string name = word.substr(0, eq);
        // Only the registry's own switches: a trace file names nothing else in this process.
        bool known = false;
        for (const auto& sw : env::kEnvSwitches) {
            known = known || (name == sw.name && sw.cls != env::EnvClass::Path);
        }
        if (known) setEnv(name, word.substr(eq + 1).c_str());
    }
    return line;
}

ReplayResult replayTrace(const std::vector<Record>& records) {
    Replayer replayer(records);
    return replayer.run();
}

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
