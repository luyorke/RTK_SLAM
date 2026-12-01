"""Exercise the installed backend's topics, export service, and shutdown."""

import csv
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger


def test_backend_node(tmp_path):
    binary = (Path(get_package_prefix('rtk_slam_backend')) / 'lib' /
              'rtk_slam_backend' / 'rtk_slam_backend_node')
    proc = subprocess.Popen([
        str(binary), '--ros-args', '-p', f'output.dir:={tmp_path}',
        '-p', 'init.min_samples:=3', '-p', 'init.min_travel_m:=0.5',
        '-p', 'keyframe.min_dist_m:=0.5', '-p', 'recapture.confirm_count:=3'])
    rclpy.init()
    probe = rclpy.create_node('backend_probe')
    odom = probe.create_publisher(Odometry, '/lio/odom', 10)
    fix = probe.create_publisher(NavSatFix, '/gnss/fix', 10)
    cloud = probe.create_publisher(PointCloud2, '/lio/cloud_body', 10)
    maps = []
    global_odom = []
    probe.create_subscription(PointCloud2, '/rtk_slam/map_cloud', maps.append, 10)
    probe.create_subscription(Odometry, '/rtk_slam/odom_global', global_odom.append, 10)
    service = probe.create_client(Trigger, '/rtk_slam/export_trajectory')

    def wait(predicate, timeout=6):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
            assert proc.poll() is None, 'backend exited prematurely'
        assert predicate()

    def stamp(ms):
        return rclpy.time.Time(nanoseconds=ms * 1_000_000).to_msg()

    def publish_odom(ms, x):
        msg = Odometry()
        msg.header.stamp = stamp(ms)
        msg.pose.pose.orientation.w = 1.
        msg.pose.pose.position.x = float(x)
        odom.publish(msg)

    def publish_fix(ms, x, unknown=False):
        msg = NavSatFix()
        msg.header.stamp = stamp(ms)
        msg.status.status = 2
        msg.longitude = x / 111319.490793
        msg.position_covariance_type = 0 if unknown else 2
        msg.position_covariance = [0.0004, 0., 0., 0., 0.0004, 0., 0., 0., 0.0016]
        fix.publish(msg)

    def publish_cloud(ms, intensity):
        fields = [PointField(name=n, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.publish(point_cloud2.create_cloud(
            Header(stamp=stamp(ms), frame_id='imu_link'), fields,
            [(0., 0., 0., float(intensity))]))

    def snapshot():
        response = service.call_async(Trigger.Request())
        wait(response.done)
        assert response.result().success
        return (tmp_path / 'traj_offline.txt').read_text()

    def decisions():
        with (tmp_path / 'rtk_decisions.csv').open() as f:
            return list(csv.DictReader(f))

    try:
        wait(lambda: all(p.get_subscription_count() for p in (odom, fix, cloud))
             and service.service_is_ready())
        # Both orders occur in practice. A non-keyframe cloud between keyframes
        # must never take the place of a missing matching cloud.
        publish_cloud(1000, 10)
        publish_odom(1000, 0.)
        publish_fix(1000, 0.)
        publish_odom(1100, 0.6)
        publish_fix(1100, 0.6)
        publish_cloud(1150, 99)
        publish_odom(1200, 1.2)
        publish_fix(1200, 1.2)
        wait(lambda: (tmp_path / 'rtk_decisions.csv').exists() and len(decisions()) == 3)
        publish_odom(1250, float('nan'))
        publish_odom(1300, 1.2)
        wait(lambda: global_odom and global_odom[-1].header.stamp == stamp(1300))
        offline = snapshot()
        assert '1.300000000' in offline
        assert '1.250000000' not in offline
        publish_cloud(1100, 11)
        publish_cloud(1200, 12)
        wait(lambda: maps and maps[-1].width == 3)
        points = point_cloud2.read_points(maps[-1], field_names=('x', 'intensity'))
        assert sorted((round(float(p[0]), 2), int(p[1])) for p in points) == [
            (0., 10), (0.6, 11), (1.2, 12)]
        assert maps[-1].header.frame_id == 'map'
        # GNSS arrives ahead of LIO during a long stop. A delayed fix with
        # real movement under the keyframe threshold must enter the graph.
        publish_fix(2300, 1.4)
        for ms in range(1400, 2400, 100):
            publish_odom(ms, 1.4)
        wait(lambda: global_odom[-1].header.stamp == stamp(2300))
        publish_fix(2400, 1.4)
        publish_odom(2400, 1.4)
        publish_fix(2500, 6.4)
        publish_odom(2500, 1.4)
        publish_fix(2600, 1.4, unknown=True)
        publish_odom(2600, 1.4)
        wait(lambda: global_odom[-1].header.stamp == stamp(2600))
        assert '2.600000000' in snapshot()
        publish_odom(2700, 1.4)
        wait(lambda: global_odom[-1].header.stamp == stamp(2700))
        assert '2.700000000' in (tmp_path / 'traj_online.txt').read_text()
        # Three stationary observations confirm recovery, with one independent
        # position constraint. A final fix ahead of odometry stays unresolved.
        for ms in (9000, 9100, 9200):
            publish_odom(ms, 1.4)
            publish_fix(ms, 1.4)
        wait(lambda: len(decisions()) == 10)
        publish_fix(9500, 1.4)
        publish_odom(9300, 1.4)
        wait(lambda: global_odom[-1].header.stamp == stamp(9300))
        proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=15) == 0
        assert '9.300000000' in (tmp_path / 'traj_offline.txt').read_text()
        rows = decisions()
        assert len(rows) == 11
        by_stamp = {float(r['stamp']): r for r in rows}
        assert by_stamp[2.3]['decision'] == 'accepted'
        assert by_stamp[2.4]['decision'] == 'skipped'
        assert by_stamp[2.5]['reason'] == 'outlier_gate'
        assert by_stamp[2.6]['reason'] == 'quality_gate'
        assert by_stamp[9.0]['reason'] == 'recapture'
        assert by_stamp[9.1]['reason'] == by_stamp[9.2]['reason'] == 'redundant_stationary'
        assert by_stamp[9.5]['reason'] == 'no_lio_at_shutdown'
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=15)
        probe.destroy_node()
        rclpy.shutdown()
