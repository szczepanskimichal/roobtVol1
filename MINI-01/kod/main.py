import mujoco          # physics
import mujoco.viewer   # 3D window

from arm import Arm    # our robot


def greet(arm, viewer):  # say hello to the guest
    #                       base, shoulder, elbow, wrist
    arm.move_smooth(viewer, [0, 111, -130, 0], 4)      # turn to the guest
    arm.move_smooth(viewer, [0, 111, -130, 0], 4)     # bow
    arm.wait(viewer, 0.5)
    arm.move_smooth(viewer, [-90, 0, 0, 0], 2)        # back up
    arm.move_smooth(viewer, [-90, 25, -25, 0], 1.5)   # raise the "hand"
    for i in range(3):                                # wave the wrist 3 times
        arm.move_smooth(viewer, [-90, 25, -25, 40], 1)
        arm.move_smooth(viewer, [-90, 25, -25, -40], 1)
    arm.move_smooth(viewer, [-90, 25, -25, 0], 0.5)   # wrist straight
    for i in range(4):                                # "clap" the gripper 4 times
        arm.open_gripper()
        arm.wait(viewer, 0.3)
        arm.close_gripper()
        arm.wait(viewer, 0.3)
    arm.move_smooth(viewer, [0, 0, 0, 0], 3)          # back home


def pick_pen(arm, viewer):  # take the pen out of the cup
    arm.open_gripper()                                # open fingers first
    arm.move_smooth(viewer, [25, -21, 122, 0], 3)     # above, behind the pen
    arm.move_smooth(viewer, [25, -14, 127, 0], 1)     # go down
    arm.move_smooth(viewer, [25, 0, 116, 0], 1.5)     # slide towards the pen
    arm.move_smooth(viewer, [25, 11, 102, 0], 1.5)    # fingers around the pen
    arm.wait(viewer, 0.5)
    arm.close_gripper()                               # grab
    arm.wait(viewer, 1)
    arm.move_smooth(viewer, [25, 3, 93, 0], 2)        # lift out of the cup


def dance(arm, viewer):  # arm out, spin around, change pose at the same time
    arm.move_smooth(viewer, [25, 30, 30, 0], 3)       # stretch the arm out
    arm.move_smooth(viewer, [90, 40, 15, 40], 4)      # spin left
    arm.move_smooth(viewer, [160, 25, 40, -40], 4)    # further left
    arm.move_smooth(viewer, [90, 40, 15, 0], 4)       # back
    arm.move_smooth(viewer, [0, 25, 40, 40], 4)       # front
    arm.move_smooth(viewer, [-90, 40, 15, -40], 4)    # spin right
    arm.move_smooth(viewer, [-160, 25, 40, 0], 4)     # far right


def give_pen(arm, viewer):  # hand the pen to you
    arm.move_smooth(viewer, [-82, 3, 93, 0], 3)       # turn to you
    arm.move_smooth(viewer, [-82, -7, 105, 0], 1.5)   # hold it out
    arm.wait(viewer, 0.5)
    arm.open_gripper()                                # let go
    arm.wait(viewer, 1)
    arm.move_smooth(viewer, [0, 0, 0, 0], 3)          # back home
    arm.go_to(viewer, 150, 0, 150, 3)    # 15 cm in front, 15 cm up
    arm.go_to(viewer, 150, 0, 60, 2)     # straight down to 6 cm
    arm.go_to(viewer, 0, 150, 60, 3)     # to the left side
    arm.go_to(viewer, 300, 0, 60, 3)     # too far: just prints a message

def ik_demo(arm, viewer):  # fingertips to points in mm, angles worked out by IK
    arm.go_to(viewer, 150, 0, 150, 3)    # 15 cm in front, 15 cm up
    arm.go_to(viewer, 150, 0, 60, 2)     # straight down to 6 cm
    arm.go_to(viewer, 0, 150, 60, 3)     # to the left side
    arm.go_to(viewer, 300, 0, 60, 3)     # too far: just prints a message

def park(arm, viewer):  # fold the arm and rest it on its end stops
    #                       base, shoulder, elbow, wrist
    arm.move_smooth(viewer, [0, 0, 0, 0], 3)          # straight up first
    arm.move_smooth(viewer, [0, 111, -130, 0], 4)     # fold: shoulder forward, elbow back

arm = Arm()            # create the robot
arm.speed = 2  # whole show twice as fast
# print(arm.angles_for(150, 0, 60))  # test the inverse kinematics function

with mujoco.viewer.launch_passive(arm.model, arm.data) as viewer:  # open window
    arm.wait(viewer, 1)    # short pause at start
    #greet(arm, viewer)     # 1. hello
    #pick_pen(arm, viewer)  # 2. take the pen
    #dance(arm, viewer)     # 3. dance with it
    #give_pen(arm, viewer)  # 4. give it to you
    ik_demo(arm, viewer)      # 4. demonstrate inverse kinematics
    park(arm, viewer)      # 5. fold and rest

    while viewer.is_running():  # keep the window open until you close it
        arm.wait(viewer, 0.1)