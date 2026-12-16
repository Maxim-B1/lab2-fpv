import time
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from .flight_state import FlightState
from .mavlink_client import MavlinkClient
from .target_controller import TargetNavigationController


class FlightTestNode(Node):
    """ROS 2 node for autonomous UAV flight control (Variant 27: dx=5.8, dy=1.1)."""

    TAKEOFF_ALTITUDE = 4.5
    HOVER_DURATION = 3.0
    DELTA_X = 5.8
    DELTA_Y = 1.1
    MAX_SPEED = 1.0

    def __init__(self) -> None:
        super().__init__("flight_test")
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.hover_started_at = None

        self.controller = TargetNavigationController(
            delta_x=self.DELTA_X,
            delta_y=self.DELTA_Y,
            target_altitude=self.TAKEOFF_ALTITUDE,
            max_speed=self.MAX_SPEED,
        )

        # ROS 2 topics for telemetry monitoring and velocity commands
        self.odom_pub = self.create_publisher(Odometry, "/ap/odometry", 10)
        self.vel_pub = self.create_publisher(TwistStamped, "/ap/cmd_vel", 10)

        self.mav = MavlinkClient("udp:127.0.0.1:14550")
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Flight test node started (Variant 27: dx=5.8, dy=1.1)")
        self.get_logger().info("Connecting to ArduPilot SITL (udp:127.0.0.1:14550)...")

    def _publish_telemetry(
        self, x: float, y: float, z: float, vx: float = 0.0, vy: float = 0.0, vz: float = 0.0
    ) -> None:
        now = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = float(z)
        self.odom_pub.publish(odom)

        vel = TwistStamped()
        vel.header.stamp = now
        vel.header.frame_id = "base_link"
        vel.twist.linear.x = float(vx)
        vel.twist.linear.y = float(vy)
        vel.twist.linear.z = float(vz)
        self.vel_pub.publish(vel)

    def control_loop(self) -> None:
        try:
            if self.state in (FlightState.FINISHED, FlightState.ERROR):
                return

            if self.state == FlightState.WAITING_FOR_SYSTEM:
                self.mav.connect(timeout_s=2.0)
                self.mav.configure_sitl(self.MAX_SPEED)
                self.get_logger().info("Connected to ArduPilot. Switching to GUIDED mode...")
                self.state = FlightState.SETTING_GUIDED
                return

            if self.state == FlightState.SETTING_GUIDED:
                self.mav.set_mode("GUIDED", timeout_s=3.0)
                self.get_logger().info("Mode GUIDED confirmed. Arming motors...")
                self.state = FlightState.ARMING
                return

            if self.state == FlightState.ARMING:
                from pymavlink import mavutil

                self.mav.master.mav.command_long_send(
                    self.mav.target_sys,
                    self.mav.target_comp,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1, 0, 0, 0, 0, 0, 0,
                )
                if self.mav.is_armed():
                    st = self.mav.get_local_state(timeout_s=0.3)
                    x0 = st[0] if st else 0.0
                    y0 = st[1] if st else 0.0
                    tx, ty = self.controller.set_start_position(x0, y0)
                    self.get_logger().info(
                        f"Armed! Start pos: ({x0:.2f}, {y0:.2f}) -> "
                        f"Target pos: ({tx:.2f}, {ty:.2f})"
                    )
                    self.mav.master.mav.command_long_send(
                        self.mav.target_sys,
                        self.mav.target_comp,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                        0,
                        0, 0, 0, 0, 0, 0,
                        float(self.TAKEOFF_ALTITUDE),
                    )
                    self.state = FlightState.TAKING_OFF
                return

            st = self.mav.get_local_state(timeout_s=0.1)
            if st is None:
                return
            x, y, z, _ = st
            self._publish_telemetry(x, y, z)

            if self.state == FlightState.TAKING_OFF:
                self.get_logger().info(
                    f"Taking off... altitude = {z:.2f} / {self.TAKEOFF_ALTITUDE:.1f} m",
                    throttle_duration_sec=1.0,
                )
                if z >= self.TAKEOFF_ALTITUDE * 0.92:
                    self.get_logger().info(
                        f"Takeoff complete ({z:.2f} m). Hovering for {self.HOVER_DURATION:.1f} s..."
                    )
                    self.hover_started_at = time.monotonic()
                    self.state = FlightState.HOVERING
                return

            if self.state == FlightState.HOVERING:
                self.mav.send_velocity_local_ned(0.0, 0.0, 0.0)
                if time.monotonic() - self.hover_started_at >= self.HOVER_DURATION:
                    self.get_logger().info(
                        f"Hover complete. Moving to target "
                        f"({self.controller.target_x:.2f}, {self.controller.target_y:.2f}, {self.TAKEOFF_ALTITUDE:.2f})..."
                    )
                    self.state = FlightState.MOVING_TO_TARGET
                return

            if self.state == FlightState.MOVING_TO_TARGET:
                cmd = self.controller.compute_velocity(x, y, z)

                if cmd.reached:
                    self.mav.send_velocity_local_ned(0.0, 0.0, 0.0)
                    self._publish_telemetry(x, y, z, 0.0, 0.0, 0.0)
                    self.get_logger().info(
                        f"Target reached! Actual position before landing: x={x:.3f}, y={y:.3f}, z={z:.3f}"
                    )
                    self.get_logger().info(f"Positioning error e = {cmd.distance_xy:.4f} m")
                    self.state = FlightState.LANDING
                    return

                self.mav.send_velocity_local_ned(cmd.vx, cmd.vy, cmd.vz)
                self._publish_telemetry(x, y, z, cmd.vx, cmd.vy, cmd.vz)
                self.get_logger().info(
                    f"Flying to target | pos=({x:.2f}, {y:.2f}, {z:.2f}) | dist={cmd.distance_xy:.2f} m",
                    throttle_duration_sec=1.0,
                )
                return

            if self.state == FlightState.LANDING:
                self.mav.send_velocity_local_ned(0.0, 0.0, 0.0)
                self.mav.set_mode("LAND", timeout_s=3.0)
                self.get_logger().info("Mode LAND set. Waiting for touchdown and disarm...")
                self.state = FlightState.WAITING_FOR_LANDING
                return

            if self.state == FlightState.WAITING_FOR_LANDING:
                armed = self.mav.is_armed()
                self.get_logger().info(
                    f"Landing... altitude = {z:.2f} m, armed = {armed}",
                    throttle_duration_sec=1.0,
                )
                if armed is False or z <= 0.22:
                    final_err = self.controller.compute_error(x, y)
                    self.get_logger().info(
                        f"Landed and disarmed! Final pos: x={x:.3f}, y={y:.3f}, z={z:.3f} | "
                        f"Final error e = {final_err:.4f} m"
                    )
                    self.get_logger().info("Mission completed successfully!")
                    self.state = FlightState.FINISHED

        except Exception as exc:
            self.get_logger().warn(f"Step retry ({self.state.name}): {exc}", throttle_duration_sec=2.0)
