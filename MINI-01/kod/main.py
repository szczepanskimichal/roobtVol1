import mujoco          # physics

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

def down_demo(arm, viewer):  # gripper always pointing down
    arm.go_down(viewer, 100, 0, 30, 3)     # in front, 3 cm above the desk
    arm.go_down(viewer, 100, 0, 12, 2)     # down, just above the desk
    arm.go_down(viewer, 100, 0, 30, 2)     # back up
    arm.go_down(viewer, 80, 80, 20, 3)     # diagonally to the left
    arm.go_down(viewer, 0, 100, 20, 3)     # fully to the left
    arm.go_down(viewer, 100, 0, 0, 2)      # into the desk: "too low", stays put
    arm.go_down(viewer, 150, 0, 30, 3)     # too far for the wrist: message

def pick_and_place(arm, viewer):  # take the block from the front, put it on the left
    arm.open_gripper()                       # open the fingers first
    arm.go_down(viewer, 100, 0, 30, 2)       # above the block
    arm.go_down(viewer, 100, 0, 12, 1.5)     # down around the block
    arm.close_gripper()                      # grab
    arm.wait(viewer, 1)                      # give the fingers time to close
    arm.go_down(viewer, 100, 0, 30, 1.5)     # lift
    arm.go_down(viewer, 0, 100, 30, 3)       # carry it to the left
    arm.go_down(viewer, 0, 100, 14, 1.5)     # put it down
    arm.open_gripper()                       # let go
    arm.wait(viewer, 1)
    arm.go_down(viewer, 0, 100, 30, 1.5)     # move away upwards

def move_block(arm, viewer, x1, y1, x2, y2):  # take a block from (x1, y1) and put it at (x2, y2)
    arm.open_gripper()                       # open the fingers first
    arm.go_down(viewer, x1, y1, 30, 2)       # above the block
    arm.go_down(viewer, x1, y1, 12, 1.5)     # down around the block
    arm.close_gripper()                      # grab
    arm.wait(viewer, 1)                      # give the fingers time to close
    arm.go_down(viewer, x1, y1, 30, 1.5)     # lift
    arm.go_down(viewer, x2, y2, 30, 3)       # carry it to the new place
    arm.go_down(viewer, x2, y2, 14, 1.5)     # put it down
    arm.open_gripper()                       # let go
    arm.wait(viewer, 1)                      # give the fingers time to open
    arm.go_down(viewer, x2, y2, 30, 1.5)     # move away upwards

def tidy_blocks(arm, viewer):  # put all five cubes in one row on the left
    move_block(arm, viewer, 100, 0, -50, 95)    # orange
    move_block(arm, viewer, 87, -50, -25, 95)   # blue
    move_block(arm, viewer, -50, -87, 0, 95)    # green
    move_block(arm, viewer, 0, -100, 25, 95)    # red
    move_block(arm, viewer, 87, 50, 50, 95)     # yellow

def stack_block(arm, viewer, x1, y1, x2, y2, level):  # put a block on the tower, level 1 = second cube
    arm.open_gripper()                        # open the fingers first
    arm.go_down(viewer, x1, y1, 30, 2)        # above the block
    arm.go_down(viewer, x1, y1, 12, 1.5)      # down around the block
    arm.close_gripper()                       # grab
    arm.wait(viewer, 1)                       # give the fingers time to close
    arm.go_down(viewer, x1, y1, 30, 1.5)      # lift
    arm.go_down(viewer, x2, y2, 36, 3)        # carry it over the tower
    arm.go_down(viewer, x2, y2, 14 + 10 * level, 1.5)  # down onto the tower, 10 mm per level
    arm.open_gripper()                        # let go
    arm.wait(viewer, 1)                       # give the fingers time to open
    arm.go_down(viewer, x2, y2, 36, 1.5)      # move away upwards

def stack_block_over(arm, viewer, x1, y1, x2, y2, level):  # same, but reaching over from the other side
    top = 14 + 10 * level                     # height to put the block down
    arm.open_gripper()                        # open the fingers first
    arm.go_over(viewer, x1, y1, 30, 2)        # above the block
    arm.go_over(viewer, x1, y1, 12, 1.5)      # down around the block
    arm.close_gripper()                       # grab
    arm.wait(viewer, 1)                       # give the fingers time to close
    arm.go_over(viewer, x1, y1, 30, 1.5)      # lift
    arm.go_over(viewer, x2, y2, top + 12, 3)  # carry it over the tower
    arm.go_over(viewer, x2, y2, top, 1.5)     # down onto the tower
    arm.open_gripper()                        # let go
    arm.wait(viewer, 1)                       # give the fingers time to open
    arm.go_over(viewer, x2, y2, top + 12, 1.5)  # move away upwards

def build_tower(arm, viewer):  # one tower, four cubes
    move_block(arm, viewer, 100, 0, 63.6, -63.6)          # orange: the base
    stack_block(arm, viewer, 87, -50, 63.6, -63.6, 1)     # blue: level 1
    stack_block(arm, viewer, 87, 50, 63.6, -63.6, 2)      # yellow: level 2
    stack_block_over(arm, viewer, 0, -100, 63.6, -63.6, 3)  # red: level 3, from the other side

def fetch_green(arm, viewer):  # look at the desk, find the green cube, put it on the left
    picture = arm.take_photo("top_cam", "photo.png")  # look at the desk
    spot = arm.find_green(picture)                    # find the green cube in the picture
    if spot is None:                                  # nothing green?
        return                                        # then there's nothing to do
    xy = arm.pixel_to_mm(spot[0], spot[1])            # picture -> desk, in mm
    print("I see the green cube at", xy)              # say what you saw
    move_block(arm, viewer, xy[0], xy[1], 0, 100)     # go there and bring it to the left

def marker_to_cup(arm, viewer):  # put the red marker into the cup, next to the blue pen
    arm.open_gripper()                          # open the fingers first
    arm.go_down(viewer, -86.6, 50, 30, 3)       # above the middle of the marker
    arm.go_down(viewer, -86.6, 50, 13, 1.5)     # down around it
    arm.close_gripper()                         # grab
    arm.wait(viewer, 1)                         # give the fingers time to close
    arm.go_down(viewer, -86.6, 50, 30, 1.5)     # lift
    arm.go_side(viewer, -138.6, 80, 190, 3)     # high up, gripper level: the marker now stands upright
    arm.go_side(viewer, 137.8, 64.3, 190, 3)    # turn to the cup, high above the pen
    arm.line_side(viewer, 137.8, 64.3, 190, 50, 4)  # straight down into the cup, gripper stays level
    arm.open_gripper()                          # let go, the marker stands in the cup
    arm.wait(viewer, 1)                         # give the fingers time to open
    arm.line_side(viewer, 137.8, 64.3, 50, 190, 3)  # straight up out of the cup

def park(arm, viewer):  # fold the arm and curl the gripper towards the body
    #                       base, shoulder, elbow, wrist
    #arm.move_smooth(viewer, [0, 0, 0, 0], 3)          # straight up first
    arm.move_smooth(viewer, [0, 111, -130, 0], 4)     # fold: shoulder forward, elbow back
    arm.move_smooth(viewer, [0, 111, -130, -60], 1.5) # curl the gripper in towards the body

arm = Arm()            # create the robot
arm.speed = 2  # whole show twice as fast
# print(arm.angles_for(150, 0, 60))  # test the inverse kinematics function

with mujoco.viewer.launch_passive(arm.model, arm.data) as viewer:  # open window
    arm.wait(viewer, 1)    # short pause at start
    
    #picture = arm.take_photo("top_cam", "photo.png")  # look at the desk
    #spot = arm.find_green(picture)                    # find the green cube in the picture
    #print("cube in the picture at pixel:", spot)      # where in the picture
    #print("cube on the desk at mm:", arm.pixel_to_mm(spot[0], spot[1]))  # where on the desk    
    fetch_green(arm, viewer)     # 4. find the green cube with the camera and fetch it
    
    #greet(arm, viewer)     # 1. hello
    #pick_pen(arm, viewer)  # 2. take the pen
    #dance(arm, viewer)     # 3. dance with it
    #give_pen(arm, viewer)  # 4. give it to you
    #ik_demo(arm, viewer)      # 4. demonstrate inverse kinematics
    #down_demo(arm, viewer)    # 4. demonstrate gripper always pointing down
    #pick_and_place(arm, viewer)  # 4. pick up and place an object
    #tidy_blocks(arm, viewer)     # 4. tidy up the desk
    #build_tower(arm, viewer)    # 4. build a tower of blocks
    #marker_to_cup(arm, viewer)  # 4. put the marker into the cup
    park(arm, viewer)      # 5. fold and rest

    while viewer.is_running():  # keep the window open until you close it
        arm.wait(viewer, 0.1)