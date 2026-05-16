# !/usr/bin/env python
# coding=utf-8

import math
import os
import sys
import threading
import time
from socket import AF_INET, SOCK_STREAM, socket, timeout

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if CURRENT_DIR not in sys.path:
    sys.path.insert(0, CURRENT_DIR)

from mavlink import *

try:
    from pynput import keyboard
except ImportError:
    keyboard = None


HOST_IP = "192.168.4.1"
HOST_PORT = 333

GCS_SYSTEM_ID = 255
GCS_COMPONENT_ID = 0
TARGET_SYSTEM_FALLBACK = 1
TARGET_COMPONENT_FALLBACK = 1
MAX_POSE_AGE_S = 2.0
MAX_HEARTBEAT_AGE_S = 3.0

CONTROL_MODE_BASE_MODES = {
    "guided": (MAV_MODE_GUIDED_DISARMED, MAV_MODE_GUIDED_ARMED),
    "auto": (MAV_MODE_AUTO_DISARMED, MAV_MODE_AUTO_ARMED),
}

CONTROL_MODE_FLAGS = {
    "guided": MAV_MODE_FLAG_GUIDED_ENABLED,
    "auto": MAV_MODE_FLAG_AUTO_ENABLED,
}

MAV_RESULT_NAMES = {
    MAV_RESULT_ACCEPTED: "ACCEPTED",
    MAV_RESULT_TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED",
    MAV_RESULT_DENIED: "DENIED",
    MAV_RESULT_UNSUPPORTED: "UNSUPPORTED",
    MAV_RESULT_FAILED: "FAILED",
    MAV_RESULT_IN_PROGRESS: "IN_PROGRESS",
}

POSITION_YAW_TARGET_MASK = (
    POSITION_TARGET_TYPEMASK_VX_IGNORE
    | POSITION_TARGET_TYPEMASK_VY_IGNORE
    | POSITION_TARGET_TYPEMASK_VZ_IGNORE
    | POSITION_TARGET_TYPEMASK_AX_IGNORE
    | POSITION_TARGET_TYPEMASK_AY_IGNORE
    | POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class datalink:
    def __init__(self):
        self.socket_tcp = socket(AF_INET, SOCK_STREAM)
        self.host_addr = (HOST_IP, HOST_PORT)
        self.f = None
        self.mav_drone = None
        self.message_drone = None
        self.msg_id = None

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.att_roll = 0.0
        self.att_pitch = 0.0
        self.att_yaw = 0.0
        self.relative_alt = 0.0
        self.batt_voltage = 0.0
        self.batt_current = 0.0

        self.running = True
        self.mav_ready = threading.Event()
        self.state_lock = threading.Lock()
        self.target_system = TARGET_SYSTEM_FALLBACK
        self.target_component = TARGET_COMPONENT_FALLBACK
        self.pose_seen = False
        self.last_pose_time = 0.0
        self.pose_source = ""
        self.heartbeat_seen = False
        self.last_heartbeat_time = 0.0
        self.heartbeat_base_mode = 0
        self.heartbeat_custom_mode = 0
        self.heartbeat_system_status = 0
        self.show_heartbeat = False
        self.command_ack_condition = threading.Condition()
        self.command_acks = {}

    class f_drone(object):
        def __init__(self, file):
            self.file = file

        def write(self, data):
            self.file.sendall(data)

    def drone(self):
        self.f = self.f_drone(self.socket_tcp)
        self.mav_drone = MAVLink(self.f, srcSystem=GCS_SYSTEM_ID, srcComponent=GCS_COMPONENT_ID)
        self.mav_ready.set()

        while self.running:
            try:
                c = self.socket_tcp.recv(1)
            except timeout:
                continue
            except OSError as exc:
                if self.running:
                    print("Receive error:", exc)
                break

            if not c:
                print("Drone connection closed")
                break

            try:
                self.message_drone = self.mav_drone.parse_char(c)
                if self.message_drone is not None:
                    self._handle_message(self.message_drone)
            except Exception as exc:
                self.message_drone = None
                print("Error parsing message:", exc)

    def _handle_message(self, message):
        self.msg_id = message.get_msgId()

        if self.msg_id == MAVLINK_MSG_ID_HEARTBEAT:
            with self.state_lock:
                self.target_system = message.get_srcSystem() or TARGET_SYSTEM_FALLBACK
                self.target_component = message.get_srcComponent() or TARGET_COMPONENT_FALLBACK
                self.heartbeat_seen = True
                self.last_heartbeat_time = time.time()
                self.heartbeat_base_mode = int(message.base_mode)
                self.heartbeat_custom_mode = int(message.custom_mode)
                self.heartbeat_system_status = int(message.system_status)
            if self.show_heartbeat:
                print("heartbeat")
        elif self.msg_id == MAVLINK_MSG_ID_GLOBAL_VISION_POSITION_ESTIMATE:
            if isinstance(message, MAVLink_global_vision_position_estimate_message):
                values = (
                    message.x / 100,
                    message.y / 100,
                    message.z / 100,
                    message.roll,
                    message.pitch,
                    message.yaw,
                )
                if not all(math.isfinite(value) for value in values):
                    return
                with self.state_lock:
                    self.pos_x = values[0]
                    self.pos_y = values[1]
                    self.pos_z = values[2]
                    self.att_roll = values[3]
                    self.att_pitch = values[4]
                    self.att_yaw = values[5]
                    self.pose_seen = True
                    self.last_pose_time = time.time()
                    self.pose_source = "GLOBAL_VISION_POSITION_ESTIMATE"
                    if self.relative_alt == 0.0:
                        self.relative_alt = self.pos_z
        elif self.msg_id == MAVLINK_MSG_ID_LOCAL_POSITION_NED:
            if isinstance(message, MAVLink_local_position_ned_message):
                values = (message.x, message.y, message.z)
                if not all(math.isfinite(value) for value in values):
                    return
                with self.state_lock:
                    self.pos_x = message.x
                    self.pos_y = message.y
                    self.pos_z = -message.z
                    if self.relative_alt == 0.0:
                        self.relative_alt = self.pos_z
                    self.pose_seen = True
                    self.last_pose_time = time.time()
                    self.pose_source = "LOCAL_POSITION_NED"
        elif self.msg_id == MAVLINK_MSG_ID_ATTITUDE:
            if isinstance(message, MAVLink_attitude_message):
                values = (message.roll, message.pitch, message.yaw)
                if not all(math.isfinite(value) for value in values):
                    return
                with self.state_lock:
                    self.att_roll = message.roll
                    self.att_pitch = message.pitch
                    self.att_yaw = message.yaw
        elif self.msg_id == MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            if isinstance(message, MAVLink_global_position_int_message):
                relative_alt = float(message.relative_alt) / 1000
                if math.isfinite(relative_alt):
                    with self.state_lock:
                        self.relative_alt = relative_alt
        elif self.msg_id == MAVLINK_MSG_ID_COMMAND_ACK:
            if isinstance(message, MAVLink_command_ack_message):
                result = MAV_RESULT_NAMES.get(message.result, str(message.result))
                print("COMMAND_ACK: command={} result={}".format(message.command, result))
                with self.command_ack_condition:
                    self.command_acks[int(message.command)] = (int(message.result), time.time())
                    self.command_ack_condition.notify_all()
        elif self.msg_id == MAVLINK_MSG_ID_STATUSTEXT:
            if isinstance(message, MAVLink_statustext_message):
                text = message.text
                if isinstance(text, bytes):
                    text = text.split(b"\0", 1)[0].decode("utf-8", errors="replace")
                else:
                    text = str(text).split("\0", 1)[0]
                if message.severity <= MAV_SEVERITY_NOTICE:
                    print("STATUSTEXT[{}]: {}".format(message.severity, text))
        elif self.msg_id == MAVLINK_MSG_ID_BATTERY_STATUS:
            if isinstance(message, MAVLink_battery_status_message):
                voltage = float(message.voltages[1]) / 1000
                current = float(message.current_battery) / 100
                if math.isfinite(voltage) and math.isfinite(current):
                    with self.state_lock:
                        self.batt_voltage = voltage
                        self.batt_current = current

    def send_heartbeat(self):
        mav = self._mav()
        mav.heartbeat_send(
            MAV_TYPE_GCS,
            MAV_AUTOPILOT_INVALID,
            MAV_MODE_FLAG_MANUAL_INPUT_ENABLED,
            0,
            MAV_STATE_STANDBY,
            1,
        )

    def set_arm(self, wait_ack=False, timeout_s=3.0):
        sent_time = time.time()
        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.command_long_send(
            target_system,
            target_component,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        print("Arm command sent")
        if wait_ack:
            self.wait_command_ack(MAV_CMD_COMPONENT_ARM_DISARM, sent_time, timeout_s)
        return True

    def set_disarm(self, wait_ack=False, timeout_s=3.0):
        sent_time = time.time()
        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.command_long_send(
            target_system,
            target_component,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        print("Disarm command sent")
        if wait_ack:
            self.wait_command_ack(MAV_CMD_COMPONENT_ARM_DISARM, sent_time, timeout_s)
        return True

    def set_takeoff(self, alt=1.0, wait_ack=False, timeout_s=3.0):
        sent_time = time.time()
        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.command_long_send(
            target_system,
            target_component,
            MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            math.nan,
            0,
            0,
            alt,
        )
        print("Takeoff command sent:", alt, "m")
        if wait_ack:
            self.wait_command_ack(MAV_CMD_NAV_TAKEOFF, sent_time, timeout_s)
        return True

    def set_land(self, wait_ack=False, timeout_s=3.0):
        sent_time = time.time()
        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.command_long_send(
            target_system,
            target_component,
            MAV_CMD_NAV_LAND,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        print("Land command sent")
        if wait_ack:
            self.wait_command_ack(MAV_CMD_NAV_LAND, sent_time, timeout_s)
        return True

    def set_control_mode(self, mode_name="guided", armed=True):
        key = str(mode_name).strip().lower()
        if key == "none":
            return True
        if key not in CONTROL_MODE_BASE_MODES:
            raise ValueError("Unsupported control mode: {}".format(mode_name))

        mav = self._mav()
        target_system, _target_component = self._target_ids()
        disarmed_mode, armed_mode = CONTROL_MODE_BASE_MODES[key]
        base_mode = armed_mode if armed else disarmed_mode
        mav.set_mode_send(target_system, base_mode, 0)
        print("{} control mode command sent: base_mode={}".format(key.upper(), base_mode))
        return True

    def wait_command_ack(self, command, sent_time, timeout_s, accepted_results=None):
        if accepted_results is None:
            accepted_results = (MAV_RESULT_ACCEPTED, MAV_RESULT_IN_PROGRESS)
        deadline = time.time() + timeout_s
        command = int(command)
        with self.command_ack_condition:
            while True:
                ack = self.command_acks.get(command)
                if ack is not None:
                    result, ack_time = ack
                    if ack_time >= sent_time:
                        if result in accepted_results:
                            return True
                        result_name = MAV_RESULT_NAMES.get(result, str(result))
                        raise RuntimeError("Command {} rejected: {}".format(command, result_name))

                remaining = deadline - time.time()
                if remaining <= 0.0:
                    raise RuntimeError("Timed out waiting for COMMAND_ACK {}".format(command))
                self.command_ack_condition.wait(timeout=remaining)

    def control_mode_ready(self, mode_name, armed=True):
        key = str(mode_name).strip().lower()
        if key == "none":
            return True, ""
        if key not in CONTROL_MODE_FLAGS:
            return False, "unsupported control mode {}".format(mode_name)

        with self.state_lock:
            if not self.heartbeat_seen:
                return False, "waiting for heartbeat mode"
            base_mode = self.heartbeat_base_mode
            custom_mode = self.heartbeat_custom_mode

        required_flag = CONTROL_MODE_FLAGS[key]
        if not (base_mode & required_flag):
            return (
                False,
                "heartbeat base_mode={} custom_mode={} does not show {} control".format(
                    base_mode, custom_mode, key
                ),
            )

        armed_flag = bool(base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
        if armed and not armed_flag:
            return False, "heartbeat base_mode={} is not armed".format(base_mode)
        if not armed and armed_flag:
            return False, "heartbeat base_mode={} is still armed".format(base_mode)
        return True, ""

    def wait_control_mode(self, mode_name, armed=True, timeout_s=5.0):
        deadline = time.time() + timeout_s
        last_reason = None
        while time.time() < deadline:
            ready, reason = self.control_mode_ready(mode_name, armed)
            if ready:
                print("{} control mode confirmed".format(str(mode_name).upper()))
                return True
            if reason != last_reason:
                print("Waiting for control mode:", reason)
                last_reason = reason
            time.sleep(0.2)
        raise RuntimeError("Timed out waiting for control mode: {}".format(last_reason))

    def set_pose(self, dx, dy, d_alt, d_yaw):
        ready, reason = self.pose_ready()
        if not ready:
            print("Position control blocked:", reason)
            return False

        with self.state_lock:
            pos_x = self.pos_x
            pos_y = self.pos_y
            relative_alt = self.relative_alt
            att_yaw = self.att_yaw

        global_dx = dx * math.cos(att_yaw) - dy * math.sin(att_yaw)
        global_dy = dx * math.sin(att_yaw) + dy * math.cos(att_yaw)
        x = pos_x + global_dx
        y = pos_y + global_dy
        alt = relative_alt + d_alt
        yaw = att_yaw + d_yaw
        self._send_local_position_target(x, y, alt, yaw)

        with self.state_lock:
            self.x = x
            self.y = y
            self.z = alt
            self.yaw = yaw
        return True

    def set_xy_pose(self, dx, dy, yaw):
        return self.set_pose(dx, dy, 0.0, yaw - self.att_yaw)

    def has_pose(self, max_age_s=MAX_POSE_AGE_S):
        ready, _reason = self.pose_ready(max_age_s)
        return ready

    def pose_ready(self, max_age_s=MAX_POSE_AGE_S):
        with self.state_lock:
            if not self.pose_seen:
                return False, "waiting for local position/yaw"
            age = time.time() - self.last_pose_time
            if age > max_age_s:
                source = self.pose_source or "position"
                return False, "{} is stale ({:.1f}s old)".format(source, age)
            return True, ""

    def prearm_ready(self):
        if not self.mav_ready.wait(timeout=0.1):
            return False, "waiting for MAVLink"
        with self.state_lock:
            if not self.heartbeat_seen:
                return False, "waiting for drone heartbeat"
            if time.time() - self.last_heartbeat_time > MAX_HEARTBEAT_AGE_S:
                return False, "drone heartbeat is stale"
        return True, ""

    def stop(self):
        self.running = False
        try:
            self.socket_tcp.close()
        except OSError:
            pass

    def _send_local_position_target(self, x, y, alt, yaw):
        if not all(math.isfinite(value) for value in (x, y, alt, yaw)):
            raise ValueError("Refusing to send non-finite local position target")

        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.set_position_target_local_ned_send(
            int(time.monotonic() * 1000) & 0xFFFFFFFF,
            target_system,
            target_component,
            MAV_FRAME_LOCAL_NED,
            POSITION_YAW_TARGET_MASK,
            x,
            y,
            -alt,
            0,
            0,
            0,
            0,
            0,
            0,
            yaw,
            0,
        )

    def _target_ids(self):
        with self.state_lock:
            return self.target_system, self.target_component

    def _mav(self):
        if not self.mav_ready.wait(timeout=2) or self.mav_drone is None:
            raise RuntimeError("MAVLink is not ready yet")
        return self.mav_drone


dl = None


def on_press(key):
    link = dl
    if link is None:
        return

    try:
        if key.char == "a":
            link.set_arm()
        elif key.char == "d":
            link.set_disarm()
        elif key.char == "t":
            link.set_takeoff()
        elif key.char == "l":
            link.set_land()
    except AttributeError:
        if format(key) == "Key.up":
            link.set_xy_pose(0.2, 0, 0)
        elif format(key) == "Key.down":
            link.set_xy_pose(-0.2, 0, 0)
        elif format(key) == "Key.right":
            link.set_xy_pose(0, 0.2, 0)
        elif format(key) == "Key.left":
            link.set_xy_pose(0, -0.2, 0)


def main():
    global dl
    link = datalink()
    dl = link

    print("data link is starting...")
    link.socket_tcp.connect(link.host_addr)
    link.socket_tcp.settimeout(1)
    drone_thread = threading.Thread(target=link.drone)
    listener = None
    try:
        drone_thread.start()
        if not link.mav_ready.wait(timeout=5):
            raise RuntimeError("MAVLink initialization timeout")
        if keyboard is None:
            raise RuntimeError("pynput is required for keyboard control")
        listener = keyboard.Listener(on_press=on_press)
        listener.start()
        while link.running:
            link.send_heartbeat()
            time.sleep(1)
    except KeyboardInterrupt:
        print("Stopping data link")
    except Exception as exc:
        print("Error:", exc)
    finally:
        link.stop()
        if listener is not None:
            listener.stop()
            listener.join(timeout=2)
        drone_thread.join(timeout=2)


if __name__ == "__main__":
    main()
