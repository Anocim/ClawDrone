"""
Pure state machine for arbitration between the F550 control nodes.

This module intentionally has no ROS dependency.  The safety node translates
keyboard keys and ROS topics into calls here, then publishes the resulting
mode.  Keeping the transitions separate makes the safety-critical behaviour
testable without Gazebo, PX4 or a running ROS graph.
"""

OFFBOARD = 'offboard'
BALL_RETRIEVER = 'ball_retriever'
EMERGENCY = 'emergency'
EMERGENCY_HOLD = 'emergency_hold'

MODES = (OFFBOARD, BALL_RETRIEVER, EMERGENCY, EMERGENCY_HOLD)


class ControlArbiter:
    """Decide which control node is allowed to publish PX4 commands."""

    def __init__(self, initial=OFFBOARD):
        """
        Create an arbiter in ``initial`` mode.

        :param initial: one of :data:`MODES`.
        :raises ValueError: if ``initial`` is not a supported mode.
        """
        if initial not in MODES:
            raise ValueError(f'Unsupported control mode: {initial!r}')
        self.mode = initial

    def _change(self, new_mode, trigger):
        """Apply a transition and return a loggable event, if it changed."""
        if new_mode == self.mode:
            return None
        event = {
            'from': self.mode,
            'to': new_mode,
            'trigger': trigger,
            'active_node': self.active_node_for(new_mode),
        }
        self.mode = new_mode
        return event

    @staticmethod
    def active_node_for(mode):
        """Return the node name allowed to publish in ``mode``."""
        if mode in (OFFBOARD, EMERGENCY_HOLD):
            return 'offboard_node'
        if mode == BALL_RETRIEVER:
            return 'ball_retriever_node'
        return None

    def active_node(self):
        """Return the node that currently owns the PX4 command topics."""
        return self.active_node_for(self.mode)

    def should_publish(self, node_name):
        """Return whether ``node_name`` may publish in the current mode."""
        return self.active_node() == node_name

    def is_holding(self):
        """Return whether the offboard node is frozen at a captured position."""
        return self.mode == EMERGENCY_HOLD

    def toggle(self):
        """Switch between manual offboard control and the autonomous mission."""
        if self.mode == OFFBOARD:
            return self._change(BALL_RETRIEVER, 'toggle_key')
        if self.mode == BALL_RETRIEVER:
            return self._change(OFFBOARD, 'toggle_key')
        return self._change(OFFBOARD, 'toggle_key_from_emergency')

    def emergency(self, trigger='emergency_key'):
        """Abort autonomy and put PX4 in POSCTL through the safety node."""
        return self._change(EMERGENCY, trigger)

    def hold(self, trigger='hold_key'):
        """Freeze the vehicle using the offboard node as a temporary holder."""
        return self._change(EMERGENCY_HOLD, trigger)

    def manual_activity(self, trigger='manual_activity'):
        """Take manual control automatically if a mission is running."""
        if self.mode == BALL_RETRIEVER:
            return self._change(OFFBOARD, trigger)
        return None

    def set_mode(self, mode, trigger='initial_mode'):
        """Set an explicit mode, used at startup by launch parameters."""
        if mode not in MODES:
            raise ValueError(f'Unsupported control mode: {mode!r}')
        return self._change(mode, trigger)
