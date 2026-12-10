import time            # for small pauses
import mujoco          # physics
import mujoco.viewer   # 3D window

from arm import Arm

arm = Arm() #create an instance of the Arm class
arm.move_joint(0, 90) #move joint/motor 0 to 90 degrees

with mujoco.viewer.launch_passive(arm.model, arm.data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(arm.model, arm.data) #step the simulation forward
        viewer.sync() #update the viewer with the new state of the simulation
        time.sleep(0.002) #wait for a short time before the next step

arm.print_joints() #call the print_joints method to print the joint names