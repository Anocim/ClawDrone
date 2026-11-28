"""Tests for the pure control arbitration state machine."""

import pytest

from f550_control.control_mode import (
    BALL_RETRIEVER,
    EMERGENCY,
    EMERGENCY_HOLD,
    OFFBOARD,
    ControlArbiter,
)


def test_default_mode_is_offboard():
    arbiter = ControlArbiter()
    assert arbiter.mode == OFFBOARD
    assert arbiter.active_node() == 'offboard_node'


def test_invalid_initial_mode_is_rejected():
    with pytest.raises(ValueError):
        ControlArbiter('landing')


def test_toggle_switches_between_the_two_control_nodes():
    arbiter = ControlArbiter()
    event = arbiter.toggle()
    assert arbiter.mode == BALL_RETRIEVER
    assert event['from'] == OFFBOARD
    assert event['to'] == BALL_RETRIEVER
    assert event['active_node'] == 'ball_retriever_node'

    event = arbiter.toggle()
    assert arbiter.mode == OFFBOARD
    assert event['trigger'] == 'toggle_key'


def test_toggle_from_emergency_returns_to_offboard():
    arbiter = ControlArbiter(EMERGENCY)
    event = arbiter.toggle()
    assert arbiter.mode == OFFBOARD
    assert event['trigger'] == 'toggle_key_from_emergency'


def test_emergency_and_hold_change_mode():
    arbiter = ControlArbiter(BALL_RETRIEVER)
    assert arbiter.emergency()['to'] == EMERGENCY
    assert arbiter.active_node() is None

    assert arbiter.hold()['to'] == EMERGENCY_HOLD
    assert arbiter.active_node() == 'offboard_node'
    assert arbiter.is_holding() is True


def test_manual_activity_only_interrupts_the_mission():
    arbiter = ControlArbiter(BALL_RETRIEVER)
    event = arbiter.manual_activity('keyboard')
    assert arbiter.mode == OFFBOARD
    assert event['trigger'] == 'keyboard'

    assert arbiter.manual_activity('keyboard') is None
    assert arbiter.mode == OFFBOARD


def test_emergency_override_uses_the_same_emergency_transition():
    arbiter = ControlArbiter(OFFBOARD)
    event = arbiter.emergency('emergency_override_topic')
    assert arbiter.mode == EMERGENCY
    assert event['trigger'] == 'emergency_override_topic'


def test_gating_allows_exactly_one_publisher_per_mode():
    arbiter = ControlArbiter()
    assert arbiter.should_publish('offboard_node') is True
    assert arbiter.should_publish('ball_retriever_node') is False

    arbiter.set_mode(BALL_RETRIEVER)
    assert arbiter.should_publish('offboard_node') is False
    assert arbiter.should_publish('ball_retriever_node') is True

    arbiter.set_mode(EMERGENCY)
    assert arbiter.should_publish('offboard_node') is False
    assert arbiter.should_publish('ball_retriever_node') is False

    arbiter.set_mode(EMERGENCY_HOLD)
    assert arbiter.should_publish('offboard_node') is True
    assert arbiter.should_publish('ball_retriever_node') is False


def test_set_mode_rejects_unknown_values():
    with pytest.raises(ValueError):
        ControlArbiter().set_mode('unknown')
