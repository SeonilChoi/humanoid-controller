"""Host-only test of the heartbeat statistics in tools/i3_link_check.py (no ROS needed).

    python3 tests/test_i3_link_check.py
"""

import importlib.util
import sys
from pathlib import Path

spec = importlib.util.spec_from_file_location("i3_link_check", Path(__file__).resolve().parents[1] / "tools" / "i3_link_check.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
HeartbeatStats = module.HeartbeatStats


def feed(stats, counters, period=0.1, major=1, delay=0.004):
    for i, c in enumerate(counters):
        if c is None:
            continue
        t = i * period
        stats.add(c, major, 1000.0 + t - delay, 1000.0 + t, t)


def main() -> int:
    failures = 0

    def check(name, cond):
        nonlocal failures
        if not cond:
            failures += 1
            print(f"FAILED: {name}")

    s = HeartbeatStats(1)
    check("nothing received fails", not s.passed(0.3))

    s = HeartbeatStats(1)
    feed(s, list(range(5, 105)))
    check("steady stream passes", s.passed(0.3))
    check("steady stream count", s.count == 100 and s.lost == 0)
    check("steady stream pause", abs(s.max_pause - 0.1) < 1e-9)
    check("steady stream age", abs(max(s.ages) - 0.004) < 1e-9)

    s = HeartbeatStats(1)
    feed(s, [1, 2, None, None, 5, 6])
    check("two lost", s.lost == 2)
    check("lost fails", not s.passed(1.0))

    s = HeartbeatStats(1)
    feed(s, [0xFFFFFFFE, 0xFFFFFFFF, 0, 1])
    check("counter wrap is not a loss", s.lost == 0 and s.passed(0.3))

    s = HeartbeatStats(1)
    feed(s, [1, 2, 3], period=0.5)
    check("slow stream fails on the pause", s.lost == 0 and not s.passed(0.3))

    s = HeartbeatStats(1)
    feed(s, [1, 2, 3], major=2)
    check("another major fails", s.wrong_major == 3 and not s.passed(0.3))

    print(f"test_i3_link_check: {failures} failed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
