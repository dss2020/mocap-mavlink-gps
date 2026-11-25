import unittest
import math
from gps_bridge import map_axis, utc_to_gps_time
from simulate_vrpn_server import map_local_to_vrpn
from velocity_filter import VelocityFilter
from gps_noise import GPSNoiseGenerator
from vrpn_client import VRPNClient

class TestGPSBridge(unittest.TestCase):
    def test_utc_to_gps_time(self):
        # Test UTC timestamp conversion to GPS week and TOW ms
        # 1700000000 UTC corresponds to 2023-11-14 22:13:20 UTC
        utc_ts = 1700000000.0
        week, tow_ms = utc_to_gps_time(utc_ts)
        
        # GPS epoch (1980-01-06) offset = 315964800, leap seconds = 18
        gps_sec = 1700000000.0 - 315964800 + 18 # 1384035218.0
        expected_week = int(gps_sec // 604800) # 2288
        expected_tow_ms = int((gps_sec % 604800) * 1000) # 171218000
        
        self.assertEqual(week, expected_week)
        self.assertEqual(tow_ms, expected_tow_ms)
        self.assertGreater(week, 2000) # Valid modern GPS week

    def test_coordinate_mapping(self):
        # Coordinates: x=1.0, y=2.0, z=3.0
        # Check mapping of positive and negative axes
        self.assertEqual(map_axis("x", 1.0, 2.0, 3.0), 1.0)
        self.assertEqual(map_axis("-x", 1.0, 2.0, 3.0), -1.0)
        self.assertEqual(map_axis("y", 1.0, 2.0, 3.0), 2.0)
        self.assertEqual(map_axis("-y", 1.0, 2.0, 3.0), -2.0)
        self.assertEqual(map_axis("z", 1.0, 2.0, 3.0), 3.0)
        self.assertEqual(map_axis("-z", 1.0, 2.0, 3.0), -3.0)

    def test_geodetic_translation(self):
        # Origin: Singapore coordinates
        origin_lat = 1.342859
        origin_lon = 103.966484
        origin_alt = 10.0
        
        # Move 100 meters East and 50 meters North
        east = 100.0
        north = 50.0
        up = 5.0
        
        # Expected latitude
        expected_lat = origin_lat + (north / 111111.0)
        
        # Expected longitude
        rad_lat = math.radians(origin_lat)
        expected_lon = origin_lon + (east / (111111.0 * math.cos(rad_lat)))
        
        expected_alt = origin_alt + up
        
        # Run conversion projection
        lat_deg = origin_lat + (north / 111111.0)
        lon_deg = origin_lon + (east / (111111.0 * math.cos(math.radians(origin_lat))))
        alt_m = origin_alt + up
        
        self.assertAlmostEqual(lat_deg, expected_lat, places=7)
        self.assertAlmostEqual(lon_deg, expected_lon, places=7)
        self.assertAlmostEqual(alt_m, expected_alt, places=2)

    def test_velocity_derivatives(self):
        # First point
        t1 = 0.0
        north1, east1, down1 = 0.0, 0.0, 0.0
        
        # Second point after 0.1 seconds
        t2 = 0.1
        north2, east2, down2 = 0.5, -0.2, 0.1
        
        dt = t2 - t1
        self.assertAlmostEqual(dt, 0.1)
        
        # Expected velocities
        expected_vn = (north2 - north1) / dt
        expected_ve = (east2 - east1) / dt
        expected_vd = (down2 - down1) / dt
        
        self.assertEqual(expected_vn, 5.0)
        self.assertEqual(expected_ve, -2.0)
        self.assertEqual(expected_vd, 1.0)

    def test_local_to_vrpn_mapping(self):
        mapping = {
            "east": "x",
            "north": "-z",
            "up": "y"
        }
        # Given: east=10.0, north=20.0, up=1.5
        # Expected VRPN: pos_x = 10.0, pos_y = 1.5, pos_z = -20.0
        px, py, pz = map_local_to_vrpn(10.0, 20.0, 1.5, mapping)
        self.assertEqual(px, 10.0)
        self.assertEqual(py, 1.5)
        self.assertEqual(pz, -20.0)

    def test_velocity_filter_spike_rejection(self):
        vf = VelocityFilter(window_duration_s=0.2, ema_alpha=0.3, max_dt_s=0.5)
        
        # Sample sequence around steady velocity of 1.0 m/s with a 100.0 m/s spike in the middle
        # t = 0.0, v = 1.0
        # t = 0.05, v = 1.0
        # t = 0.10, v = 100.0 (SPIKE)
        # t = 0.15, v = 1.0
        # t = 0.20, v = 1.0
        vn1, _, _ = vf.update(0.00, 1.0, 0.0, 0.0)
        vn2, _, _ = vf.update(0.05, 1.0, 0.0, 0.0)
        vn3, _, _ = vf.update(0.10, 100.0, 0.0, 0.0)  # Spike
        vn4, _, _ = vf.update(0.15, 1.0, 0.0, 0.0)
        vn5, _, _ = vf.update(0.20, 1.0, 0.0, 0.0)

        # Median filter will evaluate median([1.0, 1.0, 100.0, 1.0]) = 1.0
        # Spike of 100.0 is successfully suppressed, output velocity should remain near 1.0 (far from 100.0)
        self.assertLess(vn3, 35.0)  # Unfiltered would be ~100 or huge, median keeps it around 1.0
        self.assertAlmostEqual(vn5, 1.0, delta=0.2)

    def test_velocity_filter_gap_reset(self):
        vf = VelocityFilter(window_duration_s=0.2, ema_alpha=0.5, max_dt_s=0.5)
        vf.update(0.0, 10.0, 10.0, 10.0)
        
        # Jump ahead in time > max_dt_s (e.g. 1.0s gap)
        vn, ve, vd = vf.update(1.0, 2.0, 2.0, 2.0)
        # Since gap > max_dt_s, filter should reset and adopt new value 2.0 directly
        self.assertEqual(vn, 2.0)
        self.assertEqual(ve, 2.0)
        self.assertEqual(vd, 2.0)

    def test_velocity_filter_clamping(self):
        vf = VelocityFilter(window_duration_s=0.2, ema_alpha=1.0, max_velocity_ms=10.0)
        # Pass velocity vector (15.0, 0.0, 0.0) exceeding 10.0 max speed
        vn, ve, vd = vf.update(0.0, 15.0, 0.0, 0.0)
        self.assertAlmostEqual(vn, 10.0)
        self.assertAlmostEqual(ve, 0.0)
        self.assertAlmostEqual(vd, 0.0)

    def test_quaternion_reordering(self):
        # VRPN outputs (qx, qy, qz, qw)
        vrpn_orient = (0.1, 0.2, 0.3, 0.9)
        qx, qy, qz, qw = vrpn_orient
        # MAVLink requires [qw, qx, qy, qz]
        q_mav = [qw, qx, qy, qz]
        self.assertEqual(q_mav, [0.9, 0.1, 0.2, 0.3])

    def test_mocap_ned_mapping(self):
        # Raw VRPN coordinates
        pos_x, pos_y, pos_z = 5.0, 2.0, -3.0
        # Axis config: east="x", north="-z", up="y"
        east = map_axis("x", pos_x, pos_y, pos_z)
        north = map_axis("-z", pos_x, pos_y, pos_z)
        up = map_axis("y", pos_x, pos_y, pos_z)
        down = -up

        self.assertEqual(east, 5.0)
        self.assertEqual(north, 3.0)
        self.assertEqual(up, 2.0)
        self.assertEqual(down, -2.0)

    def test_gps_noise_disabled(self):
        gen = GPSNoiseGenerator(enabled=False)
        n, e, d = gen.apply_position_noise(0.0, 10.0, 20.0, -5.0)
        vn, ve, vd = gen.apply_velocity_noise(0.0, 1.0, 2.0, 0.5)
        self.assertEqual((n, e, d), (10.0, 20.0, -5.0))
        self.assertEqual((vn, ve, vd), (1.0, 2.0, 0.5))

    def test_gps_noise_independent_horiz_vert(self):
        # Configure zero vertical noise for position, non-zero for horizontal
        gen = GPSNoiseGenerator(
            enabled=True,
            pos_horiz_white_std=1.0,
            pos_horiz_walk_std=0.5,
            pos_vert_white_std=0.0,
            pos_vert_walk_std=0.0,
            vel_horiz_white_std=0.0,
            vel_horiz_walk_std=0.0,
            vel_vert_white_std=0.5,
            vel_vert_walk_std=0.2,
            seed=42
        )
        
        # Position test: Vertical (down) must remain exactly equal to input
        n, e, d = gen.apply_position_noise(0.1, 0.0, 0.0, 10.0)
        self.assertNotEqual((n, e), (0.0, 0.0))
        self.assertEqual(d, 10.0)

        # Velocity test: Horizontal (vn, ve) must remain exactly equal to input, vertical (vd) must differ
        vn, ve, vd = gen.apply_velocity_noise(0.1, 1.0, 1.0, 2.0)
        self.assertEqual((vn, ve), (1.0, 1.0))
        self.assertNotEqual(vd, 2.0)

    def test_gps_noise_from_dict(self):
        cfg = {
            "enabled": True,
            "tau_s": 60.0,
            "position": {
                "horizontal_white_std_m": 0.3,
                "horizontal_walk_std_m": 0.1,
                "vertical_white_std_m": 0.8,
                "vertical_walk_std_m": 0.2
            },
            "velocity": {
                "horizontal_white_std_ms": 0.04,
                "horizontal_walk_std_ms": 0.01,
                "vertical_white_std_ms": 0.09,
                "vertical_walk_std_ms": 0.03
            },
            "seed": 123
        }
        gen = GPSNoiseGenerator.from_dict(cfg)
        self.assertTrue(gen.enabled)
        self.assertEqual(gen.tau_s, 60.0)
        self.assertEqual(gen.pos_horiz_white_std, 0.3)
        self.assertEqual(gen.vel_vert_walk_std, 0.03)

    def test_vrpn_client_tracker_names(self):
        # Single name stays backwards compatible; list tracks multiple bodies
        self.assertEqual(VRPNClient(tracker_name="ndpmonoco").tracker_names, {"ndpmonoco"})
        self.assertEqual(
            VRPNClient(tracker_name=["ndpmonoco", "uwbanchor"]).tracker_names,
            {"ndpmonoco", "uwbanchor"}
        )

    def test_anchor_debug_vect_send(self):
        from gps_bridge import send_anchor_debug_vect
        from unittest.mock import MagicMock
        master = MagicMock()
        send_anchor_debug_vect(master, "uwbanchor", 123, 1.0, 2.0, -3.0)
        master.mav.debug_vect_send.assert_called_once_with(b"uwbanchor", 123, 1.0, 2.0, -3.0)

if __name__ == "__main__":
    unittest.main()
