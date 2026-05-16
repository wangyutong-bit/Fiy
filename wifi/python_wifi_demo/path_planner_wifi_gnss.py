#!/usr/bin/env python
# coding=utf-8

import sys

import path_planner_wifi as planner
from datalink_wifi_gnss import datalink as gnss_datalink


planner.datalink = gnss_datalink


if __name__ == "__main__":
    print("Using GNSS position source: GLOBAL_POSITION_INT lat/lon -> local N/E meters")
    sys.exit(planner.main(sys.argv[1:]))
