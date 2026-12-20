import math

import pytest

from k2_motor_tuning import strokes

CENTER, LO, HI, MARGIN = (150.0, 150.0), (-13.0, -6.5), (302.0, 301.0), 10.0


def inside(p):
    return all(LO[i] + MARGIN - 1e-6 <= p[i] <= HI[i] - MARGIN + 1e-6
               for i in range(2))


def test_motor_diagonals():
    # measured on the printer: motor x turns alone on (+1, -1)
    assert strokes.DIRECTIONS["mx"] == pytest.approx((math.sqrt(.5),
                                                      -math.sqrt(.5)))
    assert strokes.DIRECTIONS["my"] == pytest.approx((math.sqrt(.5),
                                                      math.sqrt(.5)))


def test_motor_speed():
    assert strokes.motor_speed("x", 100) == pytest.approx(100)
    assert strokes.motor_speed("y", 100) == pytest.approx(100)
    assert strokes.motor_speed("mx", 100) == pytest.approx(100 * math.sqrt(2))


def test_half_span():
    assert strokes.half_span(CENTER, LO, HI, MARGIN, (1, 0)) == \
        pytest.approx(142.0)
    diag = strokes.half_span(CENTER, LO, HI, MARGIN, strokes.DIRECTIONS["mx"])
    assert diag == pytest.approx(141.0 / math.sqrt(0.5))


@pytest.mark.parametrize("direction", ["x", "y", "mx", "my"])
def test_plan_block_stays_inside_and_times_add_up(direction):
    sts, skipped = strokes.plan_block(direction, [50, 150, 300], 10000,
                                      CENTER, LO, HI, MARGIN)
    assert not skipped and len(sts) == 6
    for st in sts:
        end = st["segments"][0][0]
        assert inside(st["start"]) and inside(end)
        dist = math.hypot(end[0] - st["start"][0], end[1] - st["start"][1])
        v, a = st["speed"], st["accel"]
        assert dist == pytest.approx(v * v / a + v * st["t_cruise"])
        assert st["t_cruise"] >= 0.22
    assert [s["sign"] for s in sts[:2]] == [1, -1]
    assert sts[1]["start"] == sts[0]["segments"][0][0]


def test_plan_block_skips_what_does_not_fit():
    sts, skipped = strokes.plan_block("x", [150, 2000], 10000, CENTER, LO,
                                      HI, MARGIN)
    assert len(sts) == 2
    assert skipped[0]["speed"] == 2000 and "free" in skipped[0]["reason"]


def test_windows_follow_the_trapezoid():
    st = strokes.plan_block("x", [300], 10000, CENTER, LO, HI, MARGIN)[0][0]
    w = strokes.windows(st)
    assert w["after_acc"][0] == pytest.approx(0.03 + strokes.EDGE)
    assert w["after_acc"][1] <= w["cruise"][0] + 1e-9
    stop = strokes.duration(st)
    assert w["after_stop"][0] == pytest.approx(stop + strokes.EDGE)
    assert w["rest"][1] < stop + strokes.POST_DWELL
    assert w["accel"] == pytest.approx((0.015, 0.028))


def test_corner():
    sts, skipped = strokes.plan_corner(150, 20000, 10, CENTER, LO, HI,
                                       MARGIN)
    assert len(sts) == 2 and not skipped
    fwd = sts[0]
    p0, (p1, _), (p2, _) = fwd["start"], fwd["segments"][0], \
        fwd["segments"][1]
    assert p0[1] == p1[1] and p1[0] == p2[0]           # +X then +Y
    assert all(inside(p) for p in (p0, p1, p2))
    w = strokes.windows(fwd)
    assert w["after_corner"][0] == pytest.approx(
        fwd["t_corner"] + (150 - 10) / 20000 + strokes.EDGE)
    _, skipped = strokes.plan_corner(150, 50, 10, CENTER, LO, HI, MARGIN)
    assert skipped
