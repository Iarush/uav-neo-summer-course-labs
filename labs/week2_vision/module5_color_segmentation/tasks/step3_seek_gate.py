"""
MIT BWSI Autonomous Drone Racing Course - UAV Neo
GNU General Public License v3.0

Week 2/3 Lab — Step 3: Seek the Gate
Yaw to center the largest cyan gate, then fly forward toward it.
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
MIN_AREA   = 400
COL_CENTER = 320
MAX_YAW    = 0.3        # yaw authority for centering
APPROACH_PITCH = 0.2    # forward speed once centered
CENTER_TOL = 90         # px error to count as centered
SEARCH_YAW = 0.2        # spin slowly when no gate is seen
TARGET_WIDTH = 300      # gate this wide (px) => close enough
GAIN = 0.0004

LOWER = neo_lab.CYAN_LOWER    # [80, 40, 150]
UPPER = neo_lab.CYAN_UPPER

HOVER_TIME = 30.0


# -- Module-level state -----------------------------------------------------
_done = False
_timer = 0.0

def reset():
    global _done
    _done = False


def update(drone):
    global _done, _timer
    if _done:
        return True
    ##################################
    #### START PUT CODE HERE #########

    # GOAL: spin until a cyan gate is found, yaw to center it, then fly forward until
    # it fills the view (bounding-box width >= TARGET_WIDTH).
    
    _timer += drone.get_delta_time()

    image = drone.camera.get_color_image() 

    gate = neo_lab.largest_cyan_gate(image, MIN_AREA)

    
    if gate is None:
        drone.flight.send_pcmd(0,0,SEARCH_YAW,0)
        return False
    
    
    box = cv2.boundingRect(gate)

    drone.flight.send_pcmd(0,0,0,0)
    box_ctr = box[0]+box[2]/2
    error = (box_ctr - COL_CENTER)/COL_CENTER
    gain =  error* GAIN
    center_yaw = uav_utils.clamp(gain, -MAX_YAW, MAX_YAW)
    drone.flight.send_pcmd(0,0,center_yaw,0)
    print(box)
    if box[2] >= TARGET_WIDTH:
        drone.flight.stop()
        print(f"[Step 3] Reached the gate (width={box[2]}px)")
        _done = True
    if error <= CENTER_TOL:
        drone.flight.send_pcmd(APPROACH_PITCH,0,0,0)



    # Tools: drone.camera.get_color_image(); neo_lab.largest_cyan_gate(image, MIN_AREA);
    #        cv2.boundingRect(contour) -> (x, y, w, h); uav_utils.clamp(...);
    #        drone.flight.send_pcmd(pitch, roll, yaw, throttle).
    #
    # No gate in view -> turn slowly (SEARCH_YAW) to find one. With a gate, the box
    # center column vs. COL_CENTER gives a yaw error; only add forward pitch once it is
    # roughly centered (within CENTER_TOL) so you turn toward it before chasing. The box
    # grows as you approach; stop when w reaches TARGET_WIDTH.


    
    return _done
    


if __name__ == "__main__":
    _drone = drone_core.create_drone()
    _launcher = neo_lab.Launcher(3.0)

    def start():
        _launcher.reset()
        reset()
        print("Step 3: Seek the Gate")

    def _update():
        if not _launcher.done:        # arm + climb to a safe height first
            _launcher.update(_drone)
            return
        if update(_drone):
            _drone.flight.land()

    _drone.set_start_update(start, _update)
    _drone.go()
