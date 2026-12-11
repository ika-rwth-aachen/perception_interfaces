# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""Separate-process ROS transport, live bag recording, and replay using synthetic detections."""

from copy import deepcopy
from contextlib import closing
import os
import signal
import sqlite3
import struct
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2, PointField
from vision_msgs.msg import ObjectHypothesis, ObjectHypothesisWithPose
from rosbag2_interfaces.srv import Resume
from perception_msgs.msg import (
    Detection2DListWithEvidence, ObjectListWithEvidence, ObjectWithEvidence, HEXAMOTION, HEXASTATIC,
)
from perception_msgs_utils import (
    initialize_state, to_detection2d_array, to_detection2d_list, to_object_list, localize_detection, refine_classification,
    sanity_check_detection2d_list_with_evidence, sanity_check_object_with_evidence,
)
from test_evidence_access import image_detection, point_cloud


def samples():
    image = image_detection()
    image.detection.detection.id = 'traffic-sign-ä'
    parent = ObjectHypothesis(class_id='TRAFFIC_SIGN', score=0.9)
    child = refine_classification(parent, 'TRAFFIC_SIGN_SPEED_LIMIT_100_KMH', 0.8)
    image.detection.detection.results = [ObjectHypothesisWithPose(hypothesis=child)]
    pixels = image.evidence.image[0].crop
    pixels.width = pixels.height = 512
    pixels.step = 512 * 3
    pixels.data = bytes(range(256)) * (pixels.step * pixels.height // 256)
    other_image = image_detection().evidence.image[0]
    other_image.header.frame_id = 'rear_camera'
    other_image.header.stamp.sec = 6
    other_image.crop.header = deepcopy(other_image.header)
    other_image.crop.data = bytes([123]) * len(other_image.crop.data)
    image.evidence.image.append(other_image)
    image.evidence.point_cloud = [point_cloud('front_lidar', 7), point_cloud('rear_lidar', 6)]
    image.evidence.point_cloud[0].data = struct.pack('<f', 1.25)
    image.evidence.point_cloud[1].data = struct.pack('<f', -2.5)
    detections = Detection2DListWithEvidence(header=deepcopy(image.detection.detection.header), detections=[image])
    metric = ObjectWithEvidence()
    initialize_state(metric.object, HEXASTATIC.MODEL_ID)
    metric.object.id = 2**64 - 1
    metric.object.existence_probability = 0.9
    metric.object.state.header.frame_id = 'map'
    metric = localize_detection(image, metric.object)
    objects = ObjectListWithEvidence(header=deepcopy(metric.object.state.header), objects=[metric])
    sanity_check_detection2d_list_with_evidence(detections)
    sanity_check_object_with_evidence(metric)
    cloud_detection = deepcopy(image)
    cloud_detection.evidence.image = []
    cloud = PointCloud2()
    cloud.header.frame_id = 'lidar'
    cloud.width, cloud.height, cloud.point_step, cloud.row_step = 2, 1, 4, 8
    cloud.fields = [PointField(name='x', datatype=PointField.FLOAT32, count=1)]
    cloud.data = struct.pack('<ff', 1.25, -2.5)
    cloud_detection.evidence.point_cloud = [cloud]
    clouds = Detection2DListWithEvidence(header=deepcopy(detections.header), detections=[cloud_detection])
    sanity_check_detection2d_list_with_evidence(clouds)
    tracked = deepcopy(image)
    tracked.detection.detection.header.stamp.sec += 1
    tracked.detection.detection.bbox.center.position.x += 10.0
    tracked_list = Detection2DListWithEvidence(header=deepcopy(tracked.detection.detection.header), detections=[tracked])
    sanity_check_detection2d_list_with_evidence(tracked_list)
    return {'images': detections, 'objects': objects,
            'tracked_images': tracked_list,
            'clouds': clouds,
            'detections': to_detection2d_list(detections),
            'standard_images': to_detection2d_array(detections), 'plain_objects': to_object_list(objects),
            'empty_detections': to_detection2d_list(Detection2DListWithEvidence(header=deepcopy(detections.header))),
            'empty_images': Detection2DListWithEvidence(header=deepcopy(detections.header))}


def publish(prefix):
    rclpy.init()
    node = rclpy.create_node('synthetic_evidence_publisher')
    messages = samples()
    publishers = {key: node.create_publisher(type(message), prefix + '/' + key, 10)
                  for key, message in messages.items()}
    deadline = time.monotonic() + 40
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            # Wait for both the test subscriber and recorder before sending large payloads.
            if all(publisher.get_subscription_count() >= 2 for publisher in publishers.values()):
                for key, message in messages.items():
                    publishers[key].publish(message)
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


def recorded_topics(bag):
    """Observe committed messages, not merely discovered topics, before stopping the recorder."""
    topics = set()
    for path in bag.glob('*.db3'):
        try:
            with closing(sqlite3.connect(f'file:{path}?mode=ro', uri=True, timeout=0.1)) as database:
                topics.update(row[0] for row in database.execute(
                    'SELECT DISTINCT topics.name FROM topics JOIN messages ON messages.topic_id = topics.id'))
        except sqlite3.OperationalError:
            pass  # The writer may still be creating its schema or committing a transaction.
    return topics


def test_live_transport_recording_and_replay(tmp_path):
    prefix = '/evidence_' + uuid.uuid4().hex
    expected = {prefix + '/' + key: message for key, message in samples().items()}
    received = set()
    failures = []
    rclpy.init()
    node = rclpy.create_node('evidence_transport_test')

    def receive(topic, message):
        if message != expected[topic]:
            failures.append(topic)
        received.add(topic)

    subscriptions = [node.create_subscription(type(message), topic,
                     lambda value, topic=topic: receive(topic, value), 10)
                     for topic, message in expected.items()]
    bag = tmp_path / 'recorded'
    log = (tmp_path / 'processes.log').open('w+')
    recorder = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(bag), *expected],
                                stdout=log, stderr=log)
    producer = subprocess.Popen([sys.executable, __file__, '--publish', prefix], stdout=log, stderr=log)
    replay = None
    try:
        deadline = time.monotonic() + 25
        while (received != set(expected) or recorded_topics(bag) != set(expected)) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert received == set(expected), 'Missing live topics: ' + str(set(expected) - received)
        assert recorded_topics(bag) == set(expected), 'Recorder has not committed all topics'
        assert not failures
        stop(producer)
        # Let DDS remove the source publishers before closing the recorder or starting playback.
        deadline = time.monotonic() + 10
        while any(node.count_publishers(subscription.topic_name) for subscription in subscriptions) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert not any(node.count_publishers(subscription.topic_name) for subscription in subscriptions)
        stop(recorder)
        assert recorder.returncode == 0, (tmp_path / 'processes.log').read_text(errors='replace')
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        recorded = set()
        while reader.has_next():
            topic, data, _ = reader.read_next()
            assert deserialize_message(data, type(expected[topic])) == expected[topic]
            recorded.add(topic)
        assert recorded == set(expected)
        del reader
        # A tiny bag may finish before discovery or large DDS fragments finish transferring.
        replay = subprocess.Popen(['ros2', 'bag', 'play', str(bag), '--start-paused',
                                   '--wait-for-all-acked', '5000'], stdout=log, stderr=log)
        resume = node.create_client(Resume, '/rosbag2_player/resume')
        assert resume.wait_for_service(timeout_sec=10)
        deadline = time.monotonic() + 10
        while not all(node.count_publishers(subscription.topic_name) for subscription in subscriptions) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert all(node.count_publishers(subscription.topic_name) for subscription in subscriptions)
        received.clear()
        future = resume.call_async(Resume.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done() and future.result() is not None
        deadline = time.monotonic() + 20
        while received != set(expected) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert received == set(expected), 'Missing replay topics: ' + str(set(expected) - received)
        assert not failures
        assert replay.wait(timeout=5) == 0
    finally:
        stop(producer)
        stop(recorder)
        if replay is not None:
            stop(replay)
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


def test_cpp_publisher_to_python_subscriber():
    prefix = '/cpp_evidence_' + uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node('evidence_cpp_interop_test')
    received = []
    subscription = node.create_subscription(Detection2DListWithEvidence, prefix, received.append, 10)
    process = None
    try:
        process = subprocess.Popen([os.environ['EVIDENCE_TEST_PUBLISHER'], prefix])
        deadline = time.monotonic() + 15
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert received
        message = received[0]
        sanity_check_detection2d_list_with_evidence(message)
        entry = message.detections[0]
        assert entry.detection.detection.id == 'cpp-sign'
        assert entry.detection.existence_probability == 0.9
        assert entry.detection.quality.value == 0.6
        assert bytes(entry.evidence.image[0].crop.data) == bytes([1, 2, 3])
        assert len(entry.evidence.image) == len(entry.evidence.point_cloud) == 2
        assert entry.evidence.image[1].header.frame_id == 'rear_camera'
        assert entry.evidence.image[1].header.stamp.sec == 1
        assert bytes(entry.evidence.image[1].crop.data) == bytes([4, 5, 6])
        for i, cloud in enumerate(entry.evidence.point_cloud):
            assert cloud.header.frame_id == f'lidar_{i}'
            assert cloud.header.stamp.sec == i + 2
            assert bytes(cloud.data) == struct.pack('<f', float(i + 1))
    finally:
        if process is not None:
            stop(process)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    publish(sys.argv[2])
