"""Check what a Foxglove client can see and do, over the real WebSocket protocol.

    ROS_DOMAIN_ID=75 python -m pytest foxglove/test_bridge.py

It publishes a fake /map, cloud and planner, so give it a ROS domain that no robot uses. On a bridge
older than 3.7.0 only test_goal_reaches_the_planner fails, because publishing is off.
"""
import asyncio
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import threading
import time

import aiohttp
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2

os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
PORT = 8796
LAUNCH = Path(__file__).with_name('bridge.launch.py')
CLOUD = '/trilio/cloud_registered'
POSE, TWIST = 'geometry_msgs/msg/PoseStamped', 'geometry_msgs/msg/TwistStamped'


@pytest.fixture(scope='module')
def robot():
    """The bridge, and a node called nav_planner that stands in for the robot."""
    rclpy.init()
    node = rclpy.create_node('nav_planner')
    node.declare_parameter('max_speed', 1.5)
    other = rclpy.create_node('sentry_link')
    other.declare_parameter('allow_motion_output', False)
    node.goals, node.commands = [], []
    node.create_subscription(PoseStamped, '/goal_pose', node.goals.append, 1)
    node.create_subscription(TwistStamped, '/cmd_vel', node.commands.append, 1)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_publisher(OccupancyGrid, '/map', latched).publish(OccupancyGrid())
    cloud = node.create_publisher(PointCloud2, CLOUD, 5)
    node.create_timer(1 / 40, lambda: cloud.publish(PointCloud2(data=bytes(120_000))))

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(other)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    bridge = subprocess.Popen(['ros2', 'launch', str(LAUNCH), f'port:={PORT}'], start_new_session=True)
    time.sleep(4)       # the bridge starts, and the map is already old when a client connects
    yield node
    os.killpg(bridge.pid, signal.SIGINT)
    bridge.wait(15)
    rclpy.shutdown()
    thread.join(5)


def client(talk):
    """Run talk(send, receive) as one client. receive(seconds) returns the texts and the messages by topic."""
    async def run():
        async with aiohttp.ClientSession() as session, session.ws_connect(
                f'http://127.0.0.1:{PORT}', protocols=['foxglove.sdk.v1'], max_msg_size=0) as socket:
            topics = {}

            async def send(message):
                await (socket.send_bytes if isinstance(message, bytes) else socket.send_json)(message)

            async def receive(seconds):
                texts, messages, end = [], {}, time.monotonic() + seconds
                while (left := end - time.monotonic()) > 0:
                    try:
                        frame = await socket.receive(timeout=left)
                    except asyncio.TimeoutError:
                        break
                    if frame.type == aiohttp.WSMsgType.TEXT:
                        text = json.loads(frame.data)
                        texts.append(text)
                        if text['op'] == 'advertise':
                            new = {c['id']: c['topic'] for c in text['channels']}
                            topics.update(new)
                            await send({'op': 'subscribe',
                                        'subscriptions': [{'id': i, 'channelId': i} for i in new]})
                    elif frame.type == aiohttp.WSMsgType.BINARY and frame.data[0] == 1:
                        topic = topics[struct.unpack_from('<I', frame.data, 1)[0]]
                        messages.setdefault(topic, []).append(frame.data)
                    elif frame.type in (aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.ERROR):
                        raise ConnectionError('the bridge closed the connection')
                return texts, messages
            return await talk(send, receive)
    return asyncio.run(run())


def publish(topic, schema, body):
    async def talk(send, receive):
        await receive(1)
        await send({'op': 'advertise', 'channels': [
            {'id': 1, 'topic': topic, 'encoding': 'json', 'schemaName': schema}]})
        texts, _ = await receive(1)
        for _ in range(5):
            await send(b'\x01' + struct.pack('<I', 1) + json.dumps(body).encode())
            await receive(0.1)
        return [t for t in texts if t['op'] == 'status']
    return client(talk)


def test_goal_reaches_the_planner(robot):
    robot.goals.clear()
    publish('/goal_pose', POSE, {'header': {'frame_id': 'map'}, 'pose': {'position': {'x': 3.0}}})
    assert robot.goals and robot.goals[0].header.frame_id == 'map' and robot.goals[0].pose.position.x == 3.0


@pytest.mark.parametrize('asked, topic', [
    ('/cmd_vel', '/cmd_vel'), ('cmd_vel', '/cmd_vel'), ('/chassis/odometry', '/chassis/odometry'),
    ('/x/goal_pose', '/x/goal_pose')])
def test_other_topics_are_refused(robot, asked, topic):
    robot.commands.clear()
    status = publish(asked, TWIST, {'twist': {'linear': {'x': 1.0}}})
    assert status       # the operator sees an error
    assert not robot.commands
    assert 'foxglove_bridge' not in [p.node_name for p in robot.get_publishers_info_by_topic(topic)]


def test_late_client_gets_the_map_and_a_slow_cloud(robot):
    _, messages = client(lambda send, receive: receive(5))
    assert len(messages['/map']) == 1
    assert 15 <= len(messages[CLOUD + '_throttle']) <= 27       # 5 Hz for 5 s
    assert CLOUD not in messages


def test_only_planner_parameters(robot):
    async def talk(send, receive):
        texts, _ = await receive(1)
        await send({'op': 'getParameters', 'parameterNames': [], 'id': 'all'})
        await send({'op': 'setParameters', 'id': 'set', 'parameters': [
            {'name': '/nav_planner.max_speed', 'type': 'float64', 'value': 0.5},
            {'name': '/sentry_link.allow_motion_output', 'value': True}]})
        return texts, (await receive(3))[0]
    hello, texts = client(talk)
    names = {p['name'] for t in texts if t.get('id') == 'all' for p in t['parameters']}
    assert names == {'/nav_planner.max_speed'}
    assert robot.get_parameter('max_speed').value == 0.5
    assert 'services' not in hello[0]['capabilities']
