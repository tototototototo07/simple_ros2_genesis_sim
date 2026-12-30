"""Exercise the C++ snake controller with a local ROS graph, without Genesis."""

import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from snake_sim_interfaces.msg import GaitState
from std_msgs.msg import Int8MultiArray, String


def test_motion_and_gait_transition():
    namespace = f'/snake_test_{os.getpid()}'
    params = Path(__file__).resolve().parents[1] / 'config' / 'parameter.yaml'
    # Run on wall time and shorten the transition for this test.
    command = [
        os.environ['SNAKE_PUBLISHER'], '--ros-args', '--params-file', str(params),
        '-r', f'__ns:={namespace}', '-r', f'/target_pos:={namespace}/target_pos',
        '-r', f'/joint_state:={namespace}/joint_state',
        '-p', 'timer_period_ms:=10', '-p', 'd_ratio:=2.0', '-p', 'radius:=0.0',
    ]
    rclpy.init(args=[])
    node = rclpy.create_node('observer', namespace=namespace)
    targets = []
    node.create_subscription(JointState, 'target_pos', targets.append, 100)
    feedback = []
    node.create_subscription(GaitState, 'gait_state', feedback.append, 10)
    gait = node.create_publisher(String, 'gait_cmd', 10)
    motion = node.create_publisher(Int8MultiArray, 'motion_cmd', 10)
    state = node.create_publisher(JointState, 'joint_state', 10)
    process = subprocess.Popen(command)

    def wait_for(done):
        deadline = time.monotonic() + 8.0
        while not done():
            assert process.poll() is None, 'controller exited unexpectedly'
            assert time.monotonic() < deadline, 'controller timed out'
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        wait_for(lambda: all(p.get_subscription_count() for p in (gait, motion, state)))
        wait_for(lambda: feedback)
        assert feedback[-1].current_gait == feedback[-1].target_gait == 'Idle'
        assert feedback[-1].transition_progress == 1.0
        assert math.isclose(feedback[-1].radius, 0.13)
        state.publish(JointState(name=['joint1'], position=[0.1]))
        gait.publish(String(data='Lateral'))
        wait_for(lambda: len(targets) >= 60 and feedback[-1].current_gait == 'Lateral')
        assert any(s.current_gait == 'Idle' and s.target_gait == 'Lateral'
                   and 0 < s.transition_progress < 1 for s in feedback)
        motion.publish(Int8MultiArray(data=[0, 0, -1]))
        motion.publish(Int8MultiArray(data=[1]))
        wait_for(lambda: len(targets) >= 70)
        assert math.isclose(targets[-1].position[1], 2.0 * 0.09 / 0.13)

        motion.publish(Int8MultiArray(data=[0, 0, 1]))
        wait_for(lambda: targets[-1].position[1] < 1.3 and feedback[-1].radius > 0.13)
        gait.publish(String(data='Helical'))
        start = len(targets)
        wait_for(lambda: len(targets) >= start + 10)
        motion.publish(Int8MultiArray(data=[0, 0, 0]))
        wait_for(lambda: len(targets) >= start + 75)
        assert targets[-1].position == targets[-10].position
        assert all(len(m.position) == 32 for m in targets)
        assert all(abs(x) <= 1.570001 for m in targets for x in m.position)

        wait_for(lambda: feedback[-1].current_gait == 'Helical')
        gait.publish(String(data='Helical'))
        wait_for(lambda: feedback[-1].transition_progress < 1.0)
        assert feedback[-1].current_gait == feedback[-1].target_gait == 'Helical'
        wait_for(lambda: feedback[-1].transition_progress == 1.0)
        motion.publish(Int8MultiArray(data=[1, -1, 0]))
        wait_for(lambda: feedback[-1].s_h > 0 and feedback[-1].psi < 0)
    finally:
        process.terminate()
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
