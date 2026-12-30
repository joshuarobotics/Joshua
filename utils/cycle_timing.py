import math


def _summary(values):
    ordered = sorted(values)
    return {
        "mean": math.fsum(ordered) / len(ordered),
        "p99": ordered[math.ceil(0.99 * len(ordered)) - 1],
        "max": ordered[-1],
    }


def cycle_report(period_us, samples):
    if not math.isfinite(period_us) or period_us <= 0 or not samples:
        raise ValueError("Expected a positive period and cycle samples")
    durations = []
    jitter = []
    skipped = 0
    for interval, duration in samples:
        if not (0 < interval < math.inf and 0 <= duration < math.inf):
            raise ValueError("Invalid cycle measurement")
        durations.append(duration)
        jitter.append(abs(interval - period_us))
        skipped += max(0, int(interval / period_us) - 1)
    return {
        "period_us": period_us,
        "samples": len(durations),
        "duration_us": _summary(durations),
        "absolute_start_jitter_us": _summary(jitter),
        "missed_deadlines": sum(d >= period_us for d in durations),
        "skipped_periods": skipped,
    }
