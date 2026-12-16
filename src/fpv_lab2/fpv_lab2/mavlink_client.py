#!/usr/bin/env python3
import math
import time
from typing import Optional, Tuple
import os, sys
sys.path.append(os.path.expanduser('~/venv-ardupilot/lib/python3.12/site-packages'))
from pymavlink import mavutil


class MavlinkClient:
    def __init__(self, connection_url: str, target_sys: int = 1, target_comp: int = 1):
        self.connection_url = connection_url
        self.target_sys = target_sys
        self.target_comp = target_comp
        self.master = None

    def connect(self, timeout_s: float = 15.0) -> None:
        self.master = mavutil.mavlink_connection(self.connection_url)
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            hb = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if hb and getattr(hb, "type", None) != mavutil.mavlink.MAV_TYPE_GCS and hb.get_srcComponent() == 1:
                self.target_sys = self.master.target_system or self.target_sys
                return
        raise TimeoutError(f"Не отримано HEARTBEAT від автопілота за {timeout_s:.1f} с")

    def set_param(self, name: str, value: float) -> None:
        param_type = getattr(mavutil.mavlink, "MAV_PARAM_TYPE_REAL32", 9)
        self.master.mav.param_set_send(
            self.target_sys,
            self.target_comp,
            name.encode("utf-8"),
            float(value),
            param_type,
        )
        time.sleep(0.15)

    def configure_sitl(self, max_speed_mps: float) -> None:
        self.set_param("FRAME_CLASS", 1.0)
        self.set_param("FRAME_TYPE", 1.0)
        self.set_param("WPNAV_SPEED", max_speed_mps * 100.0)
        self.set_param("WPNAV_ACCEL", 50.0)
        self.set_param("LOIT_SPEED", min(65.0, max_speed_mps * 100.0))
        self.master.mav.request_data_stream_send(
            self.target_sys,
            self.target_comp,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            20,
            1,
        )

    def set_mode(self, mode_name: str, timeout_s: float = 5.0) -> None:
        mode_mapping = self.master.mode_mapping() or {}
        mode_id = mode_mapping.get(mode_name)
        if mode_id is None:
            raise RuntimeError(f"Режим {mode_name} недоступний у mode_mapping()")
        self.master.mav.set_mode_send(
            self.target_sys,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg and msg.custom_mode == mode_id:
                return
        raise TimeoutError(f"Не вдалося перевести автопілот у режим {mode_name}")

    def is_armed(self) -> Optional[bool]:
        hb = self.master.recv_match(type="HEARTBEAT", blocking=False)
        if not hb:
            return None
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def arm_and_takeoff(self, target_alt_m: float, timeout_s: float = 20.0) -> Tuple[float, float]:
        self.set_mode("GUIDED")
        t_arm = time.time()
        armed = False
        while time.time() - t_arm < timeout_s:
            self.master.mav.command_long_send(
                self.target_sys,
                self.target_comp,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                1, 0, 0, 0, 0, 0, 0,
            )
            hb = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if hb and (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                armed = True
                break

        if not armed:
            raise RuntimeError("Відмова армування моторів (arm timeout)")

        start_state = self.get_local_state(timeout_s=2.0)
        start_xy = (start_state[0], start_state[1]) if start_state else (0.0, 0.0)

        self.master.mav.command_long_send(
            self.target_sys,
            self.target_comp,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0,
            float(target_alt_m),
        )

        t0 = time.time()
        while time.time() - t0 < timeout_s:
            state = self.get_local_state(timeout_s=1.0)
            if state and state[2] >= target_alt_m * 0.90:
                return start_xy
        raise TimeoutError(f"Перевищено час зльоту на висоту {target_alt_m:.1f} м")

    def get_local_state(self, timeout_s: float = 0.25):
        """Зчитує всі накопичені повідомлення MAVLink та повертає найсвіжіший стан (x, y, z, yaw)."""
        try:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
        except Exception:
            pass

        deadline = time.monotonic() + max(0.05, timeout_s)
        latest_pos = None
        latest_att = getattr(self, "_last_yaw", 0.0)

        while time.monotonic() < deadline:
            rem = max(0.005, deadline - time.monotonic())
            msg = self.master.recv_match(
                type=["LOCAL_POSITION_NED", "ATTITUDE"],
                blocking=True,
                timeout=min(0.03, rem),
            )
            if msg is None:
                if latest_pos is not None:
                    break
                continue
            mtype = msg.get_type()
            if mtype == "ATTITUDE":
                latest_att = float(msg.yaw)
                self._last_yaw = latest_att
            elif mtype == "LOCAL_POSITION_NED":
                latest_pos = (float(msg.x), float(msg.y), float(-msg.z))

        if latest_pos is not None:
            self._cached_local_state = (latest_pos[0], latest_pos[1], latest_pos[2], latest_att)
            self._cached_local_state_s = time.monotonic()
            return self._cached_local_state

        if getattr(self, "_cached_local_state", None) is not None and (time.monotonic() - getattr(self, "_cached_local_state_s", 0.0)) < 2.0:
            return self._cached_local_state
        return None

    def send_velocity_local_ned(self, vx: float, vy: float, vz_up: float = 0.0) -> None:
        """Керування вектором швидкості в локальній системі координат."""
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.target_sys,
            self.target_comp,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0.0, 0.0, 0.0,
            float(vx),
            float(vy),
            float(-vz_up),
            0.0, 0.0, 0.0,
            0.0, 0.0,
        )

    def land_and_wait(self, timeout_s: float = 35.0) -> bool:
        """Зупиняє горизонтальний рух, вмикає режим LAND і чекає приземлення."""
        self.send_velocity_local_ned(0.0, 0.0, 0.0)
        time.sleep(0.2)
        self.set_mode("LAND")
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            state = self.get_local_state(timeout_s=0.5)
            armed = self.is_armed()
            if (state and state[2] <= 0.30) or (armed is False):
                return True
        return False

