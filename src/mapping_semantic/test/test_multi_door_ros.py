"""하나의 동기 RGB-D 프레임에서 검출 두 개의 ID와 깊이 상태를 확인한다."""

import numpy as np
import pytest


def test_one_frame_updates_two_distinct_doors(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    from mapping_semantic.door_node import main
    from test_doorway import scene

    monkeypatch.setenv('ROS_DOMAIN_ID', '14')
    left_rgb, left_depth, k = scene()
    right_rgb, right_depth, _ = scene(color=(180, 30, 70), leaf=False)
    right_depth[28:150, 68:152] = 3.
    combined_rgb = np.concatenate((left_rgb, right_rgb), axis=1)
    combined_depth = np.concatenate((left_depth, right_depth), axis=1)
    k[0, 2] = 240.

    def execute(node):
        for child in ('odom', 'camera_color_optical_frame'):
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = 'map', child
            transform.transform.rotation.w = 1.
            if child != 'odom':
                transform.transform.rotation.x = -.5
                transform.transform.rotation.y = .5
                transform.transform.rotation.z = -.5
                transform.transform.rotation.w = .5
                transform.transform.translation.z = .6
            node.buffer.set_transform_static(transform, 'test')

        def send(color, depth, columns):
            rgb = node.bridge.cv2_to_imgmsg(color, encoding='rgb8')
            metric = node.bridge.cv2_to_imgmsg(depth, encoding='32FC1')
            camera = CameraInfo(width=480, height=180, k=k.flatten().tolist())
            array = Detection2DArray()
            stamp = node.get_clock().now().to_msg()
            for msg in (rgb, metric, camera, array):
                msg.header.stamp, msg.header.frame_id = stamp, 'camera_color_optical_frame'
            for x in columns:
                door = Detection2D(header=array.header)
                door.bbox.center.position.x, door.bbox.center.position.y = x, 90.
                door.bbox.size_x, door.bbox.size_y = 55., 100.
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id, hypothesis.hypothesis.score = 'door', .75
                door.results = [hypothesis]
                array.detections.append(door)
            node.images(rgb, metric, camera, array)
            node.tick()

        for _ in range(3):
            send(combined_rgb, combined_depth, (102.5, 342.5))
        known = {obj['state']: obj for obj in node.visible(node.get_clock().now().nanoseconds)}
        assert known.keys() == {'open', 'closed'}
        assert known['open']['id'] != known['closed']['id']
        assert known['open']['passage'] == 'passable' and known['open']['clear_width_m'] >= .60
        assert known['closed']['passage'] == 'blocked'
        assert node.counters['multi_door_frames'] == 2

        # 오른쪽 문은 검출이 빠져도 캐시 기하가 일치할 때 같은 ID로 재관측한다.
        send(combined_rgb, combined_depth, (102.5,))
        new = {obj['id']: obj for obj in node.visible(node.get_clock().now().nanoseconds)}
        assert new[known['open']['id']]['last_stamp_ns'] > known['open']['last_stamp_ns']
        assert node.counters['reobserved'] == 1

    monkeypatch.setattr(rclpy, 'spin', execute)
    main(['--ros-args', '-p', 'map_id:=two-doors-test'])
