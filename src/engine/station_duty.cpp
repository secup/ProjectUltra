// The transmitter's duty (docs/design/engine.md, Duty): every key-down's audio into the meter, the
// operator's reading each control step, and with a rig limit set the warnings. Nothing here holds
// the sender.

#include <atomic>
#include <optional>

#include "audio/playout.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

void StationCore::Impl::meterKeyDown(const audio::KeyDownReport& report) {
    duty_meter.keyed(report.on_air_start, report.on_air_end);
    const SampleTime length = report.on_air_end - report.on_air_start;
    if (!settings.duty_limit || length <= settings.duty_limit->longest) return;
    StationEvent event{};
    event.kind = StationEventKind::KeyDownTooLong;
    event.at = report.on_air_end;
    event.key_down = length;
    emit(event);
}

void StationCore::Impl::readDuty(SampleTime now) {
    const audio::Playout::OnAir on_air = playout.onAir();
    const std::optional<DutyMeter::Span> playing =
        on_air.start < 0 ? std::nullopt
                         : std::optional(DutyMeter::Span{.start = on_air.start, .end = on_air.end});
    const double duty = duty_meter.duty(now, playing);
    duty_now.store(duty, std::memory_order_relaxed);
    if (!settings.duty_limit) return;
    const bool over = duty > settings.duty_limit->fraction;
    if (over == duty_over) return;
    duty_over = over;
    StationEvent event{};
    event.kind = over ? StationEventKind::DutyExceeded : StationEventKind::DutyCleared;
    event.at = now;
    event.duty = duty;
    emit(event);
}

double StationCore::duty() const {
    return impl_->duty_now.load(std::memory_order_relaxed);
}

}  // namespace ultra::engine
