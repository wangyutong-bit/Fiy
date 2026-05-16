#!/usr/bin/env python
# coding=utf-8

import math
import time

import datalink_wifi as wifi


EARTH_RADIUS_M = 6378137.0
MIN_GNSS_FIX_TYPE = 3
MIN_GNSS_SATS = 6
MAX_GNSS_EPH_CM = 300
MAX_GNSS_QUALITY_AGE_S = 5.0


class datalink(wifi.datalink):
    """WiFi MAVLink datalink that uses GNSS latitude/longitude as local XY."""

    def __init__(self):
        super().__init__()
        self.gnss_origin_lat = None
        self.gnss_origin_lon = None
        self.gnss_origin_alt = None
        self.gnss_lat = None
        self.gnss_lon = None
        self.gnss_fix_type = None
        self.gnss_satellites = None
        self.gnss_eph_cm = None
        self.gnss_quality_seen = False
        self.last_gnss_quality_time = 0.0

    def _handle_message(self, message):
        self.msg_id = message.get_msgId()

        if self.msg_id == wifi.MAVLINK_MSG_ID_GPS_RAW_INT:
            self._handle_gps_raw_int(message)
            return

        if self.msg_id == wifi.MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            self._handle_global_position_int(message)
            return

        if self.msg_id in (
            wifi.MAVLINK_MSG_ID_GLOBAL_VISION_POSITION_ESTIMATE,
            wifi.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        ):
            return

        super()._handle_message(message)

    def _handle_gps_raw_int(self, message):
        if not isinstance(message, wifi.MAVLink_gps_raw_int_message):
            return

        with self.state_lock:
            self.gnss_fix_type = int(message.fix_type)
            self.gnss_satellites = int(message.satellites_visible)
            self.gnss_eph_cm = None if int(message.eph) == 65535 else int(message.eph)
            self.gnss_quality_seen = True
            self.last_gnss_quality_time = time.time()

    def _handle_global_position_int(self, message):
        if not isinstance(message, wifi.MAVLink_global_position_int_message):
            return

        lat = float(message.lat) * 1e-7
        lon = float(message.lon) * 1e-7
        alt = float(message.relative_alt) / 1000.0
        if not self._valid_lat_lon(lat, lon) or not math.isfinite(alt):
            return

        with self.state_lock:
            if self.gnss_origin_lat is None:
                self.gnss_origin_lat = lat
                self.gnss_origin_lon = lon
                self.gnss_origin_alt = alt
                print("GNSS origin set: lat={:.7f} lon={:.7f} alt={:.2f}m".format(lat, lon, alt))

            north_m, east_m = self._lat_lon_to_local_ne(lat, lon)
            self.gnss_lat = lat
            self.gnss_lon = lon
            self.pos_x = north_m
            self.pos_y = east_m
            self.pos_z = alt
            self.relative_alt = alt
            self.pose_seen = True
            self.last_pose_time = time.time()
            self.pose_source = "GNSS_GLOBAL_POSITION_INT"

            if message.hdg != 65535:
                self.att_yaw = math.radians(float(message.hdg) / 100.0)

    def _lat_lon_to_local_ne(self, lat, lon):
        origin_lat_rad = math.radians(self.gnss_origin_lat)
        d_lat_rad = math.radians(lat - self.gnss_origin_lat)
        d_lon_rad = math.radians(lon - self.gnss_origin_lon)
        north_m = d_lat_rad * EARTH_RADIUS_M
        east_m = d_lon_rad * EARTH_RADIUS_M * math.cos(origin_lat_rad)
        return north_m, east_m

    def _local_ne_to_lat_lon(self, north_m, east_m):
        origin_lat_rad = math.radians(self.gnss_origin_lat)
        lat = self.gnss_origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
        lon = self.gnss_origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(origin_lat_rad)))
        return lat, lon

    def _send_local_position_target(self, x, y, alt, yaw):
        if self.gnss_origin_lat is None or self.gnss_origin_lon is None:
            raise RuntimeError("GNSS origin is not ready")
        if not all(math.isfinite(value) for value in (x, y, alt, yaw)):
            raise ValueError("Refusing to send non-finite GNSS position target")

        lat, lon = self._local_ne_to_lat_lon(x, y)
        mav = self._mav()
        target_system, target_component = self._target_ids()
        mav.set_position_target_global_int_send(
            int(time.monotonic() * 1000) & 0xFFFFFFFF,
            target_system,
            target_component,
            wifi.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            wifi.POSITION_YAW_TARGET_MASK,
            int(round(lat * 1e7)),
            int(round(lon * 1e7)),
            alt,
            0,
            0,
            0,
            0,
            0,
            0,
            yaw,
            0,
        )

    def pose_ready(self, max_age_s=wifi.MAX_POSE_AGE_S):
        ready, reason = super().pose_ready(max_age_s)
        if not ready:
            return ready, reason

        with self.state_lock:
            if self.pose_source != "GNSS_GLOBAL_POSITION_INT":
                return False, "waiting for GNSS position"

            if self.gnss_quality_seen:
                age = time.time() - self.last_gnss_quality_time
                if age > MAX_GNSS_QUALITY_AGE_S:
                    return False, "GNSS quality is stale ({:.1f}s old)".format(age)
                if self.gnss_fix_type is not None and self.gnss_fix_type < MIN_GNSS_FIX_TYPE:
                    return False, "GNSS fix_type {} is below 3D fix".format(self.gnss_fix_type)
                if self.gnss_satellites is not None and self.gnss_satellites < MIN_GNSS_SATS:
                    return False, "GNSS satellites {} below {}".format(self.gnss_satellites, MIN_GNSS_SATS)
                if self.gnss_eph_cm is not None and self.gnss_eph_cm > MAX_GNSS_EPH_CM:
                    return False, "GNSS eph {}cm above {}cm".format(self.gnss_eph_cm, MAX_GNSS_EPH_CM)

            return True, ""

    @staticmethod
    def _valid_lat_lon(lat, lon):
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return False
        if abs(lat) > 90.0 or abs(lon) > 180.0:
            return False
        return abs(lat) > 1e-9 or abs(lon) > 1e-9
