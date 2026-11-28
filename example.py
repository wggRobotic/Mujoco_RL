from pathlib import Path
import sys
import numpy as np

build_type = "debug" if "-debug" in sys.argv else "release"

sys.path.append(str(Path(__file__).resolve().parent / "build" / build_type))

import mujoco_rl

sim = mujoco_rl.Mujoco_RL()

success = sim.start(
    "mujoco_robot.xml", 
    "",
    [
        "FL_motor", "FL_leg_motor", "FL_foot_motor",
        "FR_motor", "FR_leg_motor", "FR_foot_motor",
        "BL_motor", "BL_leg_motor", "BL_foot_motor",
        "BR_motor", "BR_leg_motor", "BR_foot_motor"
    ]
)

counter = 0

if success:
    try:
        while sim.frame(0.002):

            states = np.array(sim.read_actuators())

            position = states[0::3]
            velocities = states[1::3]
            torques = states[2::3]

            if counter % 2000 == 0:
                print([f"{x:.2f}" for x in position])
                counter = 0

            counter = counter+1

    except KeyboardInterrupt:
        pass
    
        
        