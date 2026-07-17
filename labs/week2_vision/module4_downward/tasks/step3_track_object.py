"""
MIT BWSI Autonomous Drone Racing Course - UAV Neo
GNU General Public License v3.0

Week 2/3 Lab — Step 3: Center Over the Gate
Visual-servo the drone to hover directly above the gate frame.
"""

import drone_core
import drone_utils as uav_utils
import cv2
import numpy as np

# -- Course setup: makes the shared `neo_lab` helper importable.
#    You don't need to read or change this block. --
import os as _os, sys as _sys
_d = _os.path.dirname(_os.path.realpath(__file__))
while _os.path.basename(_d) != "labs" and _os.path.dirname(_d) != _d:
    _d = _os.path.dirname(_d)
if _d not in _sys.path:
    _sys.path.insert(0, _d)
import neo_lab

# -- Constants --------------------------------------------------------------
V_MIN = 200
MIN_AREA = 300
MAX_TILT = 0.18      # pitch/roll authority
CENTER_TOL = 60      # pixels considered 'centered'
HOLD_TIME = 2.0      # seconds to stay centered before done
ROW_CENTER = 240
COL_CENTER = 320
GAIN = 0.004

# -- Module-level state -----------------------------------------------------

_done = False
_timer = 0.0

def reset():
    global _hold, _done
    _hold = 0.0
    _done = False


def update(drone):
    global _hold, _done, _timer
    if _done:
        return True
    ##################################
    #### START PUT CODE HERE #########

    # GOAL: move with pitch/roll until the gate sits in the middle of the downward
    # camera, hold that for HOLD_TIME, then finish.
    #
    # Tools: drone.camera.get_downward_image(); neo_lab.largest_bright_contour(image,
    #        V_MIN, MIN_AREA) -> contour or None; uav_utils.get_contour_center(c) ->
    #        (row, col); uav_utils.clamp(...); drone.flight.send_pcmd(...).
    #        The image center is (ROW_CENTER, COL_CENTER).
    #
    # Drive roll from the column error and pitch from the row error, each scaled to
    # MAX_TILT. Which sign centers the drone depends on how the camera is mounted --
    # pick a sign, watch which way it runs, and flip it if it diverges. With no gate
    # in view, hold position and reset your centered timer.

    


    image = drone.camera.get_downward_image()
    bright = neo_lab.largest_bright_contour(image, V_MIN, MIN_AREA)
    
    if bright is None:
        print("Bright none")
        _timer = 0.0
        return False

    center = uav_utils.get_contour_center(bright)
    area = uav_utils.get_contour_area(bright)

    error_p = ROW_CENTER - center[0]
    error_r = COL_CENTER - center[1]

    p_controller = uav_utils.clamp(GAIN * error_p, -MAX_TILT, MAX_TILT)
    r_controller = uav_utils.clamp(-GAIN * error_r, -MAX_TILT, MAX_TILT)
    drone.flight.send_pcmd(p_controller,r_controller,0,0)

    if error_p and error_r == 0:
        print("centered")
        _timer += drone.get_delta_time()
        if _timer > HOLD_TIME:
            _done = True

    return _done


if __name__ == "__main__":
    _drone = drone_core.create_drone()
    _launcher = neo_lab.Launcher(3.0)

    def start():
        _launcher.reset()
        reset()
        print("Step 3: Center Over the Gate")

    def _update():
        if not _launcher.done:        # arm + climb to a safe height first
            _launcher.update(_drone)
            return
        if update(_drone):
            _drone.flight.land()

    _drone.set_start_update(start, _update)
    _drone.go()