"""
joystick_control.py - Manual drive + automatic pipe mode switch.
 Left stick  : surge (up/down) / sway (left/right)
 Right stick : heave (up/down) / yaw (left/right)
 Button 0 (A): ARM manual     Button 1 (B): DISARM (emergency stop)
 Button 2 (X): AUTO (pipe)    Button 3 (Y): back to MANUAL
Axis/button numbers vary per joystick: edit CONFIG below.
Usage: python joystick_control.py [serial_port] [--sim]   (--sim = fake Mega, no hardware)
"""
import sys
import time

import cv2
import pygame

from auto_pipe import AutoPipe
from rov_link import AUTO, DISARM, MANUAL, RovLink

CONFIG = {"axis_surge": 1, "axis_sway": 0, "axis_heave": 3, "axis_yaw": 2,
          "btn_arm": 0, "btn_disarm": 1, "btn_auto": 2, "btn_manual": 3,
          "deadzone": 0.1, "camera": 0}

sim = "--sim" in sys.argv
args = [a for a in sys.argv[1:] if not a.startswith("--")]
if sim:
    from sim_mega import FakeMega
    link = RovLink(ser=FakeMega())
else:
    link = RovLink(args[0] if args else "/dev/ttyACM0")

pygame.init()
js = pygame.joystick.Joystick(0)
js.init()
auto = AutoPipe(link, cv2.VideoCapture(CONFIG["camera"]))
mode = DISARM


def ax(i):
    v = js.get_axis(CONFIG[i])
    return 0 if abs(v) < CONFIG["deadzone"] else v * 100


try:
    while True:
        for e in pygame.event.get():
            if e.type == pygame.JOYBUTTONDOWN:
                if e.button == CONFIG["btn_arm"] or e.button == CONFIG["btn_manual"]:
                    mode = MANUAL
                elif e.button == CONFIG["btn_disarm"]:
                    mode = DISARM
                elif e.button == CONFIG["btn_auto"]:
                    auto = AutoPipe(link, auto.cam)    # reset state, lock current depth
                    mode = AUTO
        if mode == MANUAL:
            link.set_command(MANUAL, -ax("axis_surge"), ax("axis_sway"), -ax("axis_heave"), ax("axis_yaw"))
        elif mode == AUTO:
            link.set_command(AUTO, *auto.step())
            if auto.done:
                print("End of pipe reached -> back to MANUAL")
                mode = MANUAL
        else:
            link.set_command(DISARM)
        if link.telemetry.get("leak"):
            mode = DISARM
        time.sleep(0.05)
except KeyboardInterrupt:
    link.close()
