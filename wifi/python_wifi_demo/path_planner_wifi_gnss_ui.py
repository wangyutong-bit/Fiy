#!/usr/bin/env python
# coding=utf-8

import os
import sys

import path_planner_wifi_ui as ui


CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
ui.PLANNER_SCRIPT = os.path.join(CURRENT_DIR, "path_planner_wifi_gnss.py")


if __name__ == "__main__":
    sys.exit(ui.main())
