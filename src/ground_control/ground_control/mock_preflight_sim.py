#!/usr/bin/env python3
"""Dry-run ROS 2 mock telemetry publisher for testing Pre-Flight & WebSocket GCS.

Publishes realistic Primus V5 / Magis V2 telemetry for 1..4 drones so you can
test the entire Pre-Flight Validation Matrix, GO/NO-GO arming lock, 2D arena
visualization, and KILL ALL flow on a laptop without physical hardware.

Example:
    ros2 run ground_control mock_preflight_sim --ros-args -p num_drones:=4 -p fault:=none
    ros2 run ground_control mock_preflight_sim --ros-args -p num_drones:=4 -p fault:=collision
"""

import json
import math
import random
import time

import rclpy
from custom_msgs.msg import PlutoMsg, SensorMsg
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


MOCK_UIDS = {
    1: "002d0037-54305317-2035374b",
    2: "00250033-4748570a-20373134",
    3: "00260027-4748570a-20373134",
    4: "00290041-4748570a-20373134",
}


class MockPreflightSim(Node):
    """Simulates 1..4 Pluto drones with optional fault injection."""

    def __init__(self):
        super().__init__("mock_preflight_sim")
        self.declare_parameter("num_drones", 4)
        self.declare_parameter("fault", "none")  # none|low_battery|baro_on|collision|duplicate_uid|i2c_storm|oob_path

        self.num_drones = max(1, min(4, int(self.get_parameter("num_drones").value)))
        self.fault = str(self.get_parameter("fault").value).strip().lower()
        self.drone_ids = list(range(1, self.num_drones + 1))

        self.armed = {d: False for d in self.drone_ids}
        self.arm_time = {d: None for d in self.drone_ids}
        self.i2c_err = {d: 3 + d for d in self.drone_ids}
        self.radius = 0.65

        # Initial resting positions evenly spaced on a 0.65 m circle
        self.spawn = {}
        for idx, d in enumerate(self.drone_ids):
            ang = 2.0 * math.pi * idx / max(self.num_drones, 1)
            self.spawn[d] = (self.radius * math.cos(ang), self.radius * math.sin(ang), 0.02)

        self.pubs = {}
        for d in self.drone_ids:
            p = f"/d{d}"
            self.pubs[d] = {
                "sensor": self.create_publisher(SensorMsg, f"{p}_sensor_data", 10),
                "fc_status": self.create_publisher(String, f"{p}_fc_status", 10),
                "odom": self.create_publisher(Odometry, f"{p}_odom", 10),
                "cmd": self.create_publisher(PlutoMsg, f"{p}_drone_command", 10),
                "armed": self.create_publisher(Bool, f"{p}_armed", 10),
                "sp": self.create_publisher(Odometry, f"{p}_trajectory_setpoint", 10),
                "path": self.create_publisher(Path, f"{p}_trajectory_path", 10),
            }
            self.create_subscription(Bool, f"{p}_arm", lambda m, did=d: self._on_arm(did, m), 10)
            self.create_service(Trigger, f"{p}_calibrate_acc", lambda req, res, did=d: self._on_cal(did, res))

        self.create_timer(0.02, self._tick_50hz)   # 50 Hz cmd + sensor + odom
        self.create_timer(0.5, self._tick_2hz)     # 2 Hz fc_status + path
        self.get_logger().info(
            f"MockPreflightSim running for drones {self.drone_ids} (fault={self.fault}). "
            "Note: NET_01/NET_02 expect real node names when not mocked."
        )

    def _on_arm(self, d: int, msg: Bool):
        if msg.data and not self.armed[d]:
            self.armed[d] = True
            self.arm_time[d] = time.monotonic()
            self.get_logger().info(f"Mock Drone {d} ARMED")
        elif not msg.data and self.armed[d]:
            self.armed[d] = False
            self.arm_time[d] = None
            self.get_logger().info(f"Mock Drone {d} DISARMED")
        self.pubs[d]["armed"].publish(Bool(data=self.armed[d]))

    def _on_cal(self, d: int, res: Trigger.Response):
        res.success = not self.armed[d]
        res.message = f"Mock Drone {d} ACC calibrated" if res.success else "Refused: armed"
        return res

    def _planned_pose(self, d: int, t_flight: float):
        idx = d - 1
        ang0 = 2.0 * math.pi * idx / max(self.num_drones, 1)
        sx, sy, sz = self.spawn[d]
        z_target = 1.0
        if self.fault == "oob_path" and d == 1:
            sx = 1.7
        if t_flight <= 2.0:
            u = max(0.0, t_flight / 2.0)
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            return sx, sy, sz + s * (z_target - sz)
        tau = t_flight - 2.0
        r = 0.12 if (self.fault == "collision" and d in (1, 2)) else self.radius
        theta = ang0 + 0.65 * tau
        z = z_target + 0.15 * math.sin(2.0 * theta)
        return r * math.cos(theta), r * math.sin(theta), z

    def _tick_50hz(self):
        stamp = self.get_clock().now().to_msg()
        for d in self.drone_ids:
            t_fl = (time.monotonic() - self.arm_time[d]) if (self.armed[d] and self.arm_time[d]) else 0.0
            if self.armed[d]:
                px, py, pz = self._planned_pose(d, t_fl)
                px += random.gauss(0.0, 0.008)
                py += random.gauss(0.0, 0.008)
                pz += random.gauss(0.0, 0.006)
            else:
                sx, sy, sz = self.spawn[d]
                px = sx + random.gauss(0.0, 0.002)
                py = sy + random.gauss(0.0, 0.002)
                pz = sz + random.gauss(0.0, 0.002)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "world"
            odom.pose.pose.position.x = px
            odom.pose.pose.position.y = py
            odom.pose.pose.position.z = pz
            odom.pose.pose.orientation.w = 1.0
            self.pubs[d]["odom"].publish(odom)

            if self.armed[d]:
                spx, spy, spz = self._planned_pose(d, t_fl)
                sp = Odometry()
                sp.header.stamp = stamp
                sp.header.frame_id = "world"
                sp.pose.pose.position.x = spx
                sp.pose.pose.position.y = spy
                sp.pose.pose.position.z = spz
                sp.pose.pose.orientation.w = 1.0
                self.pubs[d]["sp"].publish(sp)

            sens = SensorMsg()
            sens.roll = 0
            sens.pitch = 0
            sens.yaw = int((110 + 15 * d + random.gauss(0, 0.8)) % 360)
            sens.acc_x = 0.0
            sens.acc_y = -2.0
            sens.acc_z = 511.0
            sens.gyro_x = float(random.randint(-2, 2))
            sens.gyro_y = float(random.randint(-2, 2))
            sens.gyro_z = float(random.randint(-2, 2))
            sens.mag_x = -64.0 + random.gauss(0, 3.0)
            sens.mag_y = 161.0 + random.gauss(0, 4.0)
            sens.mag_z = -101.0 + random.gauss(0, 3.0)
            sens.alt = float(pz)
            sens.battery = 3.55 if (self.fault == "low_battery" and d == 1) else (4.10 - 0.02 * d)
            sens.rssi = 0
            self.pubs[d]["sensor"].publish(sens)

            cmd = PlutoMsg()
            cmd.rc_roll = 1500
            cmd.rc_pitch = 1500
            cmd.rc_yaw = 1500
            cmd.rc_throttle = 1500 if self.armed[d] else 1000
            cmd.rc_aux1 = 1500 if self.fault == "baro_on" else 1800
            cmd.rc_aux2 = 1500
            cmd.rc_aux3 = 1500 if self.fault == "baro_on" else 1000
            cmd.rc_aux4 = 1500 if self.armed[d] else 1200
            cmd.pluto_index = d
            self.pubs[d]["cmd"].publish(cmd)

    def _tick_2hz(self):
        stamp = self.get_clock().now().to_msg()
        for d in self.drone_ids:
            if self.fault == "i2c_storm" and d == 1:
                self.i2c_err[d] += 10
            modes = ["ANGLE"]
            flags = 0x02
            if self.fault == "baro_on":
                modes.extend(["BARO", "HEADFREE"])
                flags |= 0x28
            if self.armed[d]:
                modes.append("ARM")
                flags |= 0x01

            uid = MOCK_UIDS[1] if (self.fault == "duplicate_uid" and d == 2) else MOCK_UIDS[d]
            low_bat = (self.fault == "low_battery" and d == 1)
            fcs = {
                "drone_id": d,
                "connected": True,
                "variant": "MAGIS V2",
                "board_name": "PRIMUS V5",
                "build_date": "03-11-2026",
                "build_time": "11:16:12",
                "uid": uid,
                "pid_hash": "a1b2c3d4e5f6",
                "cycle_time_us": 128,
                "i2c_errors": self.i2c_err[d],
                "sensor_mask": 7,
                "sensors": {"ACC": True, "BARO": True, "MAG": True, "GPS": False, "SONAR": False},
                "flight_mode_flags": flags,
                "active_modes": modes,
                "motors": [1450, 1450, 1450, 1450] if self.armed[d] else [1000, 1000, 1000, 1000],
                "rc": [
                    1500, 1500, 1500,
                    1500 if self.armed[d] else 1000,
                    1500 if self.fault == "baro_on" else 1800,
                    1500,
                    1500 if self.fault == "baro_on" else 1000,
                    1500 if self.armed[d] else 1200,
                ],
                "trim_pitch": 5,
                "trim_roll": -2,
                "battery_v": 3.55 if low_bat else (4.10 - 0.02 * d),
                "current_ma": 130,
                "mah_drawn": 10,
                "mah_remaining": 110 if low_bat else 530,
                "battery_soc_pct": 18 if low_bat else 88,
                "battery_warning": 2 if low_bat else 0,
            }
            self.pubs[d]["fc_status"].publish(String(data=json.dumps(fcs)))
            self.pubs[d]["armed"].publish(Bool(data=self.armed[d]))

            path = Path()
            path.header.stamp = stamp
            path.header.frame_id = "world"
            for k in range(61):
                px, py, pz = self._planned_pose(d, 12.0 * k / 60.0)
                ps = PoseStamped()
                ps.header.stamp = stamp
                ps.header.frame_id = "world"
                ps.pose.position.x = px
                ps.pose.position.y = py
                ps.pose.position.z = pz
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.pubs[d]["path"].publish(path)


def main(args=None):
    rclpy.init(args=args)
    sim_node = MockPreflightSim()
    companions = []
    for d in sim_node.drone_ids:
        bridge_n = Node(f"pluto_node_d{d}")
        bridge_n.create_subscription(PlutoMsg, f"/d{d}_drone_command", lambda _m: None, 10)
        companions.extend([
            bridge_n,
            Node(f"pluto_server_d{d}"),
            Node(f"pluto_trajectory_controller_d{d}"),
            Node(f"aruco_localization_d{d}"),
        ])

    executor = SingleThreadedExecutor()
    executor.add_node(sim_node)
    for n in companions:
        executor.add_node(n)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for n in [sim_node] + companions:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
