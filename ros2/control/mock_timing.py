import re

from utils.cycle_timing import cycle_report


def mock_timing_report(samples, diagnostics, log):
    terminal = re.search(
        r"joshua_board_1 mock cycle failed: cycle=(\d+) interval_us=([\d.]+) "
        r"duration_us=([\d.]+) rate_hz=(\d+)",
        log,
    )
    samples = dict(samples)
    if terminal:
        cycle, interval, duration, rate = terminal.groups()
        interval = float(interval)
        if cycle == "1" and interval == 0:
            interval = None
        samples[int(cycle)] = (interval, float(duration))
    elif samples:
        rate = diagnostics.get("update_rate")
    else:
        return None
    if rate is None:
        report = {
            "error": "Missing Controller Manager update_rate in /diagnostics",
            "samples": len(samples),
        }
    else:
        report = cycle_report(1e6 / float(rate), list(samples.values()))
    report.update(
        workload="arm.pbtxt, one mock board, two held position commands",
        clock="steady_clock",
        terminal_fault=terminal is not None,
        missing_samples=max(samples) - min(samples) + 1 - len(samples),
        manager={
            key: diagnostics[key]
            for key in (
                "periodicity.average",
                "joshua_board_1.read_cycle.execution_time",
                "joint_state_broadcaster.execution_time",
                "position_controller.execution_time",
                "joshua_board_1.write_cycle.execution_time",
            )
            if key in diagnostics
        },
    )
    return report
