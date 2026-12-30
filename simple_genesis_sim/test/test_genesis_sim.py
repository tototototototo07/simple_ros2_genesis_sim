"""Check the ROS message boundary without starting a renderer or a DDS participant."""

import threading
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Pose, Quaternion
import pytest
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from simple_genesis_sim.genesis_sim import GenesisSim


@pytest.fixture
def sim(monkeypatch):
    monkeypatch.setattr('rclpy.ok', lambda: True)
    return SimpleNamespace(
        jnt_names=['left', 'right'], lock=threading.Lock(),
        target_joint_positions=[0.3, 0.4], get_logger=Mock(),
        link_pose_msg=Pose(), publisher_link_pose=Mock(),
        clock_msg=Clock(), publisher_clock=Mock(),
        joint_state_msg=JointState(), publisher_joint_state=Mock(),
    )


def test_target_follows_joint_names(sim):
    msg = JointState(name=['right', 'left'], position=[1.0, 2.0])
    GenesisSim.joint_callback(sim, msg)
    assert sim.target_joint_positions == [2.0, 1.0]


@pytest.mark.parametrize('names, positions', [
    ([], []),
    (['left'], [0.1]),
    (['left', 'right'], [0.1]),
    (['left', 'right'], [0.1, 0.2, 0.3]),
    (['left', 'left'], [0.1, 0.2]),
    (['left', 'other'], [0.1, 0.2]),
    (['left', 'right'], [float('nan'), 0.2]),
    (['left', 'right'], [0.1, float('inf')]),
])
def test_bad_target_preserves_previous_command(sim, names, positions):
    GenesisSim.joint_callback(sim, JointState(name=names, position=positions))
    assert sim.target_joint_positions == [0.3, 0.4]


def test_link_pose_quaternion_order(sim):
    GenesisSim.pub_link_pose(sim, [0.0]*3, [1.0, 0.0, 0.0, 0.0])
    assert sim.link_pose_msg.orientation == Quaternion(w=1.0)
    GenesisSim.pub_link_pose(sim, [0.0]*3, [0.0, 0.6, 0.0, 0.8])
    assert sim.link_pose_msg.orientation == Quaternion(x=0.6, y=0.0, z=0.8, w=0.0)


def test_joint_state_uses_same_step_as_clock(sim):
    GenesisSim.pub_clock(sim, 1.15)
    GenesisSim.pub_joint_state(sim, sim.jnt_names, [1.0, 2.0], [], [])
    assert sim.clock_msg.clock.sec == 1
    assert sim.clock_msg.clock.nanosec == 150_000_000
    assert sim.joint_state_msg.header.stamp == sim.clock_msg.clock
