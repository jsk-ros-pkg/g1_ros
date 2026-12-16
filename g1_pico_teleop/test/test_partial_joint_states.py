# SPDX-License-Identifier: BSD-3-Clause
"""Check hand feedback freshness when model joints publish independently."""

from types import SimpleNamespace

from sensor_msgs.msg import JointState

from g1_pico_teleop.hand.hand_command import joint_names
from g1_pico_teleop.hand.hand_ros_adapter_node import PicoHandAdapter


def test_neck_does_not_refresh_hand(monkeypatch):
    """A neck message cannot make an old hand sample usable again."""
    state = SimpleNamespace(
        _joint_positions={}, _joint_state_received_at={}, _joint_state_timeout=0.5
    )
    monkeypatch.setattr("time.monotonic", lambda: 1.0)
    hand = JointState(name=list(joint_names("left")), position=[0.0] * 6)
    PicoHandAdapter._on_joint_state(state, hand)
    assert PicoHandAdapter._measured_native6(state, "left", 1.1) is not None
    monkeypatch.setattr("time.monotonic", lambda: 2.0)
    neck = JointState(name=["neck_pitch_joint"], position=[0.1])
    PicoHandAdapter._on_joint_state(state, neck)
    assert PicoHandAdapter._measured_native6(state, "left", 2.1) is None
