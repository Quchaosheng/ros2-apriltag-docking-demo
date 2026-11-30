import math

from demo2_apriltag_docking.tag_policy import (
    Detection,
    DockSpec,
    load_dock_specs,
    TagGate,
)
import pytest


def make_detection(
    tag_id=0,
    *,
    hamming=0,
    margin=60.0,
    stamp=1.0,
    x=1.0,
    y=0.0,
    yaw=0.0,
):
    return Detection(tag_id, hamming, margin, stamp, x, y, yaw)


@pytest.fixture
def dock():
    return DockSpec(0, 'demo_charge_dock', 'charging_dock', 'tag36h11:0')


@pytest.fixture
def gate(dock):
    return TagGate(
        specs={0: dock},
        min_margin=50.0,
        max_hamming=0,
        confirmations=3,
        confirmation_window=0.5,
        publish_period=0.1,
        loss_timeout=0.5,
        max_translation_jump=0.25,
        max_yaw_jump=math.radians(20.0),
    )


def test_load_dock_specs_converts_yaml_keys():
    specs = load_dock_specs(
        {
            'docks': {
                '0': {
                    'dock_id': 'demo_charge_dock',
                    'dock_type': 'charging_dock',
                    'tag_frame': 'tag36h11:0',
                }
            }
        }
    )

    assert specs == {
        0: DockSpec(0, 'demo_charge_dock', 'charging_dock', 'tag36h11:0')
    }


@pytest.mark.parametrize(
    'raw',
    [
        {},
        {'docks': []},
        {'docks': {-1: {'dock_id': 'a', 'dock_type': 'b', 'tag_frame': 'c'}}},
        {'docks': {0: {'dock_id': '', 'dock_type': 'b', 'tag_frame': 'c'}}},
        {
            'docks': {
                0: {'dock_id': 'same', 'dock_type': 'a', 'tag_frame': 'tag:0'},
                1: {'dock_id': 'same', 'dock_type': 'b', 'tag_frame': 'tag:1'},
            }
        },
        {
            'docks': {
                0: {'dock_id': 'a', 'dock_type': 'a', 'tag_frame': 'tag:0'},
                '0': {'dock_id': 'b', 'dock_type': 'b', 'tag_frame': 'tag:1'},
            }
        },
    ],
)
def test_load_dock_specs_rejects_invalid_mapping(raw):
    with pytest.raises(ValueError):
        load_dock_specs(raw)


def test_rejects_no_tag(gate):
    assert gate.evaluate([], now=1.0).reason == 'NO_TAG'


def test_rejects_unknown_tag(gate):
    result = gate.evaluate([make_detection(tag_id=99)], now=1.0)
    assert result.reason == 'UNKNOWN_TAG'


def test_rejects_low_margin(gate):
    result = gate.evaluate([make_detection(margin=49.9)], now=1.0)
    assert result.reason == 'LOW_MARGIN'


def test_rejects_bad_hamming(gate):
    result = gate.evaluate([make_detection(hamming=1)], now=1.0)
    assert result.reason == 'HAMMING'


def test_rejects_multiple_tags(gate):
    result = gate.evaluate(
        [make_detection(tag_id=0), make_detection(tag_id=1)],
        now=1.0,
    )
    assert result.reason == 'MULTI_TAG'


def test_requires_three_consecutive_frames(gate, dock):
    first = gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    second = gate.evaluate([make_detection(stamp=1.1)], now=1.1)
    third = gate.evaluate([make_detection(stamp=1.2)], now=1.2)

    assert first.reason == 'CONFIRMING'
    assert second.reason == 'CONFIRMING'
    assert third.accepted is True
    assert third.reason == 'ACCEPTED'
    assert third.dock == dock


def test_tag_switch_requires_three_new_confirmations(gate):
    other_dock = DockSpec(1, 'backup_dock', 'charging_dock', 'tag36h11:1')
    gate.specs[1] = other_dock
    for now in (1.0, 1.1, 1.2):
        gate.evaluate([make_detection(tag_id=0, stamp=now)], now=now)

    first = gate.evaluate([make_detection(tag_id=1, stamp=1.4)], now=1.4)
    second = gate.evaluate([make_detection(tag_id=1, stamp=1.5)], now=1.5)
    third = gate.evaluate([make_detection(tag_id=1, stamp=1.6)], now=1.6)

    assert first.reason == 'CONFIRMING'
    assert second.reason == 'CONFIRMING'
    assert third.accepted is True
    assert third.dock == other_dock


def test_confirmation_window_restarts(gate):
    assert gate.evaluate([make_detection(stamp=1.0)], now=1.0).reason == 'CONFIRMING'
    assert gate.evaluate([make_detection(stamp=1.1)], now=1.1).reason == 'CONFIRMING'
    assert gate.evaluate([make_detection(stamp=1.7)], now=1.7).reason == 'CONFIRMING'
    assert gate.evaluate([make_detection(stamp=1.8)], now=1.8).reason == 'CONFIRMING'
    assert gate.evaluate([make_detection(stamp=1.9)], now=1.9).accepted is True


def test_replays_of_one_observation_never_confirm(gate):
    """Issue #16: three copies of a single source frame must not confirm."""
    detection = make_detection(stamp=100.0)

    reasons = [
        gate.evaluate([detection], now=now).reason
        for now in (1.0, 1.05, 1.1)
    ]

    assert reasons == ['CONFIRMING', 'REPEATED_OBSERVATION', 'REPEATED_OBSERVATION']


def test_distinct_source_stamps_confirm(gate):
    first = gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    second = gate.evaluate([make_detection(stamp=1.1)], now=1.05)
    third = gate.evaluate([make_detection(stamp=1.2)], now=1.1)

    assert [first.reason, second.reason] == ['CONFIRMING', 'CONFIRMING']
    assert third.accepted is True


def test_backward_source_stamp_resets_confirmation(gate):
    gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    gate.evaluate([make_detection(stamp=1.1)], now=1.05)

    rewound = gate.evaluate([make_detection(stamp=0.5)], now=1.1)
    next_frame = gate.evaluate([make_detection(stamp=0.6)], now=1.15)

    assert rewound.reason == 'CONFIRMING'
    assert next_frame.reason == 'CONFIRMING'


def test_distinct_frames_outside_the_window_never_confirm(gate):
    """Distinct samples still have to land inside the confirmation window."""
    first = gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    second = gate.evaluate([make_detection(stamp=1.1)], now=1.3)
    third = gate.evaluate([make_detection(stamp=1.2)], now=1.7)

    assert first.reason == 'CONFIRMING'
    assert second.reason == 'CONFIRMING'
    assert third.reason == 'CONFIRMING'
    assert third.accepted is False


def test_backward_ros_clock_resets_confirmation(gate):
    """A ROS clock that jumps backwards must not carry a run across the jump."""
    gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    gate.evaluate([make_detection(stamp=1.1)], now=1.05)

    jumped = gate.evaluate([make_detection(stamp=1.2)], now=0.5)
    after = gate.evaluate([make_detection(stamp=1.3)], now=0.55)

    assert jumped.reason == 'CONFIRMING'
    assert jumped.accepted is False
    assert after.reason == 'CONFIRMING'
    assert after.accepted is False


def test_rate_limits_confirmed_pose(gate):
    gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    gate.evaluate([make_detection(stamp=1.1)], now=1.1)
    assert gate.evaluate([make_detection(stamp=1.2)], now=1.2).accepted is True

    limited = gate.evaluate([make_detection(stamp=1.25)], now=1.25)
    refreshed = gate.evaluate([make_detection(stamp=1.31)], now=1.31)

    assert limited.reason == 'RATE_LIMITED'
    assert refreshed.accepted is True


def test_translation_jump_resets_confirmation(gate):
    gate.evaluate([make_detection(stamp=1.0)], now=1.0)
    gate.evaluate([make_detection(stamp=1.1)], now=1.1)
    gate.evaluate([make_detection(stamp=1.2)], now=1.2)

    jumped = gate.evaluate(
        [make_detection(stamp=1.4, x=1.30)],
        now=1.4,
    )
    next_sample = gate.evaluate(
        [make_detection(stamp=1.5, x=1.02)],
        now=1.5,
    )

    assert jumped.reason == 'POSE_JUMP'
    assert next_sample.reason == 'CONFIRMING'


def test_yaw_jump_uses_wrapped_angle(gate):
    gate.evaluate([make_detection(stamp=1.0, yaw=math.radians(179.0))], now=1.0)
    gate.evaluate([make_detection(stamp=1.1, yaw=math.radians(179.0))], now=1.1)
    gate.evaluate([make_detection(stamp=1.2, yaw=math.radians(179.0))], now=1.2)

    wrapped = gate.evaluate(
        [make_detection(stamp=1.4, yaw=math.radians(-179.0))],
        now=1.4,
    )

    assert wrapped.reason == 'ACCEPTED'


def test_reports_tag_loss_after_timeout(gate):
    gate.evaluate([make_detection(stamp=1.0)], now=1.0)

    assert gate.loss_reason(now=1.5) is None
    assert gate.loss_reason(now=1.51) == 'TAG_LOST'


def test_tag_loss_requires_confirmation_after_recovery(gate):
    for now in (1.0, 1.1, 1.2):
        gate.evaluate([make_detection(stamp=now)], now=now)

    assert gate.loss_reason(now=1.8) == 'TAG_LOST'
    assert gate.evaluate(
        [make_detection(stamp=1.8)], now=1.8
    ).reason == 'CONFIRMING'


def test_recovery_resets_confirmation_before_loss_timer_runs(gate):
    for now in (1.0, 1.1, 1.2):
        gate.evaluate([make_detection(stamp=now)], now=now)

    recovered = gate.evaluate([make_detection(stamp=1.8)], now=1.8)

    assert recovered.reason == 'CONFIRMING'


def gate_kwargs(dock, **overrides):
    kwargs = {
        'specs': {0: dock},
        'min_margin': 50.0,
        'max_hamming': 0,
        'confirmations': 3,
        'confirmation_window': 0.5,
        'publish_period': 0.1,
        'loss_timeout': 0.5,
        'max_translation_jump': 0.25,
        'max_yaw_jump': math.radians(20.0),
    }
    kwargs.update(overrides)
    return kwargs


@pytest.mark.parametrize(
    'name,value',
    [
        ('confirmations', 0),
        ('confirmations', -1),
        ('confirmations', 2.5),
        ('max_hamming', -1),
        ('loss_timeout', 0.0),
        ('loss_timeout', -0.5),
        ('confirmation_window', 0.0),
        ('max_translation_jump', 0.0),
        ('max_translation_jump', -0.25),
        ('max_yaw_jump', 0.0),
        ('publish_period', -0.1),
    ],
)
def test_rejects_out_of_range_gate_parameters(dock, name, value):
    with pytest.raises(ValueError, match=name):
        TagGate(**gate_kwargs(dock, **{name: value}))


@pytest.mark.parametrize(
    'name,value',
    [
        ('min_margin', math.nan),
        ('min_margin', math.inf),
        ('confirmation_window', math.inf),
        ('loss_timeout', math.nan),
        ('publish_period', math.inf),
    ],
)
def test_rejects_non_finite_gate_parameters(dock, name, value):
    with pytest.raises(ValueError, match=name):
        TagGate(**gate_kwargs(dock, **{name: value}))


def test_rejects_empty_specs(dock):
    with pytest.raises(ValueError, match='specs'):
        TagGate(**gate_kwargs(dock, specs={}))


@pytest.mark.parametrize(
    'name,value',
    [
        ('confirmations', 1),
        ('max_hamming', 0),
        ('publish_period', 0.0),
    ],
)
def test_accepts_boundary_gate_parameters(dock, name, value):
    assert TagGate(**gate_kwargs(dock, **{name: value})) is not None


@pytest.mark.parametrize(
    'field,value',
    [
        ('margin', float('nan')),
        ('margin', float('inf')),
        ('margin', float('-inf')),
        ('stamp', float('nan')),
        ('stamp', float('inf')),
        ('x', float('nan')),
        ('x', float('inf')),
        ('y', float('nan')),
        ('y', float('-inf')),
        ('yaw', float('nan')),
        ('yaw', float('inf')),
    ],
)
def test_rejects_non_finite_detection_values(gate, field, value):
    detection = make_detection(**{field: value})
    result = gate.evaluate([detection], 1.0)
    assert result.accepted is False
    assert result.reason == 'NON_FINITE'
    assert result.detection is None


@pytest.mark.parametrize('tag_id', [0.0, '0', None, True])
def test_rejects_non_integer_tag_id(gate, tag_id):
    detection = make_detection(tag_id=tag_id)
    result = gate.evaluate([detection], 1.0)
    assert result.accepted is False
    assert result.reason == 'MALFORMED'


@pytest.mark.parametrize('hamming', [0.0, '0', None, True])
def test_rejects_non_integer_hamming(gate, hamming):
    detection = make_detection(hamming=hamming)
    result = gate.evaluate([detection], 1.0)
    assert result.accepted is False
    assert result.reason == 'MALFORMED'


def test_non_finite_sample_cannot_confirm_or_preserve_progress(gate):
    # One good frame, then a NaN frame, then another good frame: the run has to
    # start over rather than treat the bad sample as the middle confirmation.
    # Each good frame carries its own source stamp so the run is not confused
    # with a replay of one observation.
    assert gate.evaluate([make_detection(stamp=1.0)], 1.0).reason == 'CONFIRMING'
    assert gate.evaluate(
        [make_detection(stamp=1.05, margin=float('nan'))], 1.05).reason == 'NON_FINITE'
    third = gate.evaluate([make_detection(stamp=1.1)], 1.1)
    assert third.reason == 'CONFIRMING'
    assert third.accepted is False
