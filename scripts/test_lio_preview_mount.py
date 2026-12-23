"""Check the isolated RViz anchor without nodes or a running LiDAR."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation


def test_first_imu_pose_is_mapped_to_mount():
    pytest.importorskip('rclpy')
    from nav_msgs.msg import Odometry
    from view_point_lio_live import installation, start_transform

    mounting = {
        'lidar_xyz': '-0.06 -0.11 -0.04667', 'lidar_rpy': '0.01 -0.02 2.33',
        'lidar_imu_in_lidar_xyz': '-0.007698 -0.014655 0.00667',
        'lidar_imu_in_lidar_rpy': '0 0 0',
    }
    pose = Odometry()
    pose.header.frame_id = 'lio_init'
    p = pose.pose.pose.position
    p.x, p.y, p.z = .5, -.2, .1
    q = pose.pose.pose.orientation
    q.w = 0.
    assert start_transform(installation(mounting), pose) is None
    initial = Rotation.from_euler('xyz', [.18, -.11, -.03])
    q.x, q.y, q.z, q.w = initial.as_quat().tolist()
    anchor = start_transform(installation(mounting), pose)
    assert (anchor.header.frame_id, anchor.child_frame_id) == ('boat_start', 'lio_init')
    t, r = anchor.transform.translation, anchor.transform.rotation
    correction = Rotation.from_quat([r.x, r.y, r.z, r.w])
    lidar = Rotation.from_euler('xyz', [.01, -.02, 2.33])
    np.testing.assert_allclose((correction * initial).as_matrix(), lidar.as_matrix(), atol=1e-9)
    expected = lidar.apply([-.007698, -.014655, .00667]) + [-.06, -.11, -.04667]
    actual = correction.apply([p.x, p.y, p.z]) + [t.x, t.y, t.z]
    np.testing.assert_allclose(actual, expected, atol=1e-9)
