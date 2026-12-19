"""Score one audited S5a cell under docs/study/s5a/README.md.

Inputs are values from paired_calls.load. The campaign owns plan coverage,
build provenance and the comparison between stationary and fading cells.
"""

import math

from check_call_pair import check_totals
from paired_calls import air_samples, cell_of, estimate, match, require


RUNGS = range(1, 14)  # Wideband catalog in base/rung.hpp.
COUNTS = ("climbs", "judged_climbs", "failed_climbs", "repeated_climbs", "drops")
COSTS = ("failed_climb_cost", "repeated_climb_cost")


def count(text):
    require(text.isascii() and text.isdecimal() and str(int(text)) == text,
            "expected a nonnegative integer")
    return int(text)


def amount(text):
    require(text.isascii() and text == text.strip() and "_" not in text, "invalid number")
    value = float(text)
    require(0 <= value < math.inf, "expected a finite nonnegative value")
    return value


def possible_failures(ascents, failed, repeated, repeat_cost):
    # trace.cpp counts every return by ascent after a first failed peak,
    # including an unjudged final return. Only a peak (up then down) can fail.
    # For each feasible (returns, distinct failed rungs), retain the maximum
    # failures. Every count from one per such rung to that maximum is possible.
    states = {(0, 0): 0}
    for peaks in ascents.values():
        choices = states.copy()  # No failure at this rung.
        eligible = 0
        for later, peak in enumerate(reversed(peaks)):
            if not peak or later > repeated:
                continue
            eligible += 1
            for (returns, distinct), limit in states.items():
                key = returns + later, distinct + 1
                if key[0] <= repeated and key[1] <= failed:
                    choices[key] = max(choices.get(key, 0), limit + eligible)
        states = choices
    return any(returns == repeated and distinct <= failed <= limit and
               (failed > distinct) == bool(repeat_cost)
               for (returns, distinct), limit in states.items())


def climbs(record):
    required = {*COUNTS, "settled_rungs", "failed_climb_cost_bytes", "repeated_climb_cost_bytes"}
    require(required <= record.keys(), "incomplete climb record")
    values = {field: count(record[field]) for field in COUNTS}
    cost, retry = [amount(record[key + "_bytes"]) for key in COSTS]
    path = []
    for token in record["settled_rungs"].split():
        rung, _, bursts = token.partition("x")
        code = count(rung)
        require(code in RUNGS and count(bursts) and (not path or code != path[-1]),
                "invalid settled run")
        path.append(code)
    # Missing settlements or wrong reads can separate the receiver's path
    # from the sender's burst histogram. Only the former defines climbs.
    ascents = {}
    up = judged = drops = 0
    for i, rung in enumerate(path[1:], 1):
        if rung < path[i - 1]:
            drops += 1
        else:
            up += 1
            judged += i + 1 < len(path)
            ascents.setdefault(rung, []).append(i + 1 < len(path) and path[i + 1] < rung)
    require((up, judged, drops) == (values["climbs"], values["judged_climbs"], values["drops"]),
            "climbs disagree with settled runs")
    failed = values["failed_climbs"]
    require((cost > 0) == (failed > 0) and (not retry or retry < cost),
            "invalid climb shortfalls")
    require(possible_failures(ascents, failed, values["repeated_climbs"], retry),
            "impossible failed or repeated climbs")
    return dict(values, failed_climb_cost_bytes=cost, repeated_climb_cost_bytes=retry)


def exposure(events, calls, half_width):
    totals = {key: sum(event[key] for event in events) for key in COUNTS}
    for kind in ("failed", "repeated"):
        totals[f"calls_with_{kind}_climb"] = sum(e[kind + "_climbs"] > 0 for e in events)
    # Zero-cost calls and failed deliveries stay in both means. The trigger
    # uses the commands interval's half-width, not a pooled cost per second.
    for name, flag in zip(COSTS, ("bound_campaign", "c_retry_campaign")):
        costs = [event[name + "_bytes"] for event in events]
        total = sum(costs)
        rate = sum(8 * size / call.elapsed_s for size, call in zip(costs, calls)) / len(calls)
        require(math.isfinite(total) and math.isfinite(rate), "climb cost overflow")
        totals[name + "_bytes"] = total
        totals[name + "_bps"] = rate
        totals[flag] = rate > half_width
    return dict(totals, commands_half_width_bps=half_width)


def diagnostics(summary, calls):
    duplicate = count(summary["audit_duplicates"])
    require(duplicate <= count(summary["audit_members"]), "too many duplicates")
    delivered = [int(c.record["stream_bytes"]) for c in calls if c.rate]
    require(sum(delivered) <= count(summary["audit_capacity_bytes"]), "insufficient capacity")
    shannon = float(summary["shannon_bps"])
    require(all(8 * int(c.record["stream_bytes"]) / c.elapsed_s <= shannon
                for c in calls if c.rate), "delivered stream above Shannon")
    end = sum(air_samples(c.elapsed_s) for c in calls) / 48000
    metrics = {"duplicates": duplicate}
    for key in ("data_deaf_s", "ack_deaf_s", "control_deaf_s", "clipped_s"):
        metrics[key] = amount(summary["audit_" + key])
        require(metrics[key] <= end, "diagnostic exceeds audited duration")
    return metrics


def arm_result(summary, calls):
    fields = ("mean_bps", "mean_low95", "mean_high95")
    required = {*fields, "connect_s", "failed_s", "failures", "transfer_bps", "pooled_bps"}
    require(required <= summary.keys(), "incomplete sweep summary")
    require(all(0 < amount(summary[key]) for key in ("shannon_bps", "occupied_hz", "raw_bps")),
            "invalid physical ceiling")
    timeout = count(summary["timeout_samples"]) / 48000
    for call in calls:
        record = call.record
        require({"first_sent_rung", "item_bytes", "transfer_s"} <= record.keys(),
                "incomplete sweep record")
        require(call.elapsed_s <= timeout and
                all(int(pair.partition("=")[0]) in RUNGS for pair in record["sent_rungs"].split()),
                "invalid duration or transmitted rung")
    elapsed = sum(call.elapsed_s for call in calls)
    check_totals(summary, [c.record for c in calls], elapsed)
    spans = [float(c.record["connect_s"]) for c in calls if c.record["connect_s"]]
    connect = sum(spans) / len(spans) if spans else ""
    require(math.isclose(amount(summary["connect_s"]), connect) if spans else
            summary["connect_s"] == "", "wrong mean connect time")
    rates = estimate([c.rate for c in calls])
    for field, value in zip(fields, rates):
        require(math.isclose(amount(summary[field]), value), f"wrong {field}")
    failed = [c.elapsed_s for c in calls if not c.rate]
    return dict(zip(fields, rates), elapsed_s=elapsed, connected=len(spans), connect_s=connect,
                failures=len(failed), failed_s=sum(failed), **diagnostics(summary, calls))


def verdict(losses, delivered, delta, upper):
    if losses:
        return "lost_delivery"
    if not delivered:
        return "floor"
    if delta >= 0:
        return "no_regression"
    return "regression" if upper < 0 else "unresolved"


def analyze(hold_cell, commands_cell):
    """Return one flat CSV row. Require the current audited whole-call schema."""
    a, b = hold_cell[1], commands_cell[1]
    require((a["arm"], a["policy"]) == ("hold", "no_receiver_commands") and
            (b["arm"], b["policy"]) == ("commands", "provisional"), "wrong arms or policies")
    require(cell_of(a) == cell_of(b), "different cells")
    require(a["geometry"] == "wide" and a["trace"] == "station_only" and
            a["initial_rung"] != "auto" and count(a["initial_rung"]) in RUNGS,
            "expected fixed wideband calls")
    audit, pairs = match(hold_cell, commands_cell)
    require(audit == "clean", "S5a requires audited calls")
    hold = [x for _, x, _ in pairs]
    commands = [y for _, _, y in pairs]
    losses = " ".join(str(s) for s, x, y in pairs if x.rate and not y.rate)
    gains = " ".join(str(s) for s, x, y in pairs if y.rate and not x.rate)
    delta, low, high = estimate([y.rate - x.rate for _, x, y in pairs])
    delivered = any(x.rate or y.rate for _, x, y in pairs)
    row = dict(seeds=len(pairs), audit=audit, loss_seeds=losses, gain_seeds=gains,
               mean_delta_bps=delta, bps_low95=low, bps_high95=high,
               verdict=verdict(losses, delivered, delta, high))
    for summary, calls in ((a, hold), (b, commands)):
        result = arm_result(summary, calls)
        row.update({summary["arm"] + "_" + key: value for key, value in result.items()})
        events = [climbs(call.record) for call in calls]
        if summary["arm"] == "commands":
            half_width = (result["mean_high95"] - result["mean_low95"]) / 2
            row.update(exposure(events, commands, half_width))
    return row
