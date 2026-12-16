import math
import time
import mujoco  # pyright: ignore[reportMissingImports]
from PIL import Image  # pyright: ignore[reportMissingImports]

class Arm:  # my robot as 1 object
    def __init__(self):  # runs once when the object is created
        self.model = mujoco.MjModel.from_xml_path("model/scene.xml")  # load the robot from the xml file
        self.data = mujoco.MjData(self.model)  # state of the simulation (angles, speeds, ...)
        self.speed = 1.0   # speed knob: 1 = normal, 2 = twice as fast, 0.5 = half
        self.min_z = 10    # safety floor: fingertips never lower than 10 mm above the desk
        park = [0, 111, -130, -60]  # parked angles in degrees: base, shoulder, elbow, wrist
        for i in range(4):  # the 4 arm joints, one by one
            self.data.qpos[i] = math.radians(park[i])  # put the joint there right away
            self.data.ctrl[i] = math.radians(park[i])  # and tell its motor to hold it there
        mujoco.mj_forward(self.model, self.data)  # recalculate where all the parts are now

    def print_joints(self):  # print the names of the joints in the model
        for i in range(self.model.njnt):  # every joint, one by one
            name = self.model.joint(i).name  # its name
            print(i, name)  # number and name

    def move_joint(self, number, angle_deg):  # set one joint at once
        radians = math.radians(angle_deg)  # degrees -> radians
        self.data.ctrl[number] = radians  # target for that joint's motor

    def wait(self, viewer, seconds):  # let the simulation run for a while
        step_time = self.model.opt.timestep  # length of one simulation step
        steps = int(seconds / step_time)  # how many steps fit in that time
        for i in range(steps):
            mujoco.mj_step(self.model, self.data)  # one step of physics
            viewer.sync()  # show it in the window
            time.sleep(step_time)  # real-time pace

    def open_gripper(self):  # open the fingers
        self.data.ctrl[4] = 0.007  # motor 4 = gripper, 7 mm per finger

    def close_gripper(self):  # close the fingers
        self.data.ctrl[4] = 0.0  # 0 = fully closed

    def move_smooth(self, viewer, angles_deg, seconds):  # move joints 0-3 gently
        seconds = seconds / self.speed  # faster knob = less time for the move
        start = []  # angles now, in degrees
        for i in range(4):
            start.append(math.degrees(self.data.ctrl[i]))
        step_time = self.model.opt.timestep  # length of one simulation step
        steps = int(seconds / step_time)  # how many small moves
        for step in range(1, steps + 1):
            part = step / steps  # 0 -> 1: how far along the move we are
            ease = 3 * part**2 - 2 * part**3  # smooth start and stop
            for i in range(4):
                angle = start[i] + (angles_deg[i] - start[i]) * ease  # in-between angle
                self.move_joint(i, angle)  # move joint i there
            mujoco.mj_step(self.model, self.data)  # one step of physics
            viewer.sync()  # show it in the window
            time.sleep(step_time)  # real-time pace

    def angles_for(self, x, y, z):  # point in mm -> 4 angles in degrees (wrist straight)
        if z < self.min_z:  # below the safety floor?
            print("too low:", z, "mm, minimum is", self.min_z)  # say it
            return None  # and don't move
        L1 = 80  # upper arm: shoulder -> elbow
        L2 = 162.7  # forearm + gripper: elbow -> fingertips
        base = math.degrees(math.atan2(y, x))  # J1: turn towards the point
        r = math.sqrt(x**2 + y**2)  # how far the point is, seen from above
        h = z - 60  # height above the shoulder (shoulder is 60 mm up)
        d = math.sqrt(r**2 + h**2)  # straight line shoulder -> point
        if d > L1 + L2:  # too far, the arm can't reach
            print("too far:", round(d), "mm")  # say it
            return None  # and give up
        c = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)  # cosine of the elbow angle
        elbow = math.degrees(math.acos(c))  # J3: elbow bend
        a = math.atan2(r, h)  # direction to the point, from vertical
        b = math.atan2(L2 * math.sin(math.radians(elbow)), L1 + L2 * math.cos(math.radians(elbow)))  # tilt caused by the bent elbow
        shoulder = math.degrees(a - b)  # J2: shoulder lean
        return [base, shoulder, elbow, 0]  # wrist straight

    def go_to(self, viewer, x, y, z, seconds):  # drive the fingertips to a point
        angles = self.angles_for(x, y, z)  # work out the angles
        if angles is not None:  # only if the point is reachable
            self.move_smooth(viewer, angles, seconds)  # and go there gently

    def angles_down(self, x, y, z):  # point in mm -> angles with the gripper pointing straight down
        if z < self.min_z:  # below the safety floor?
            print("too low:", z, "mm, minimum is", self.min_z)  # say it
            return None  # and don't move
        L1 = 80  # upper arm: shoulder -> elbow
        L2 = 80  # forearm: elbow -> wrist (J4)
        G = 82.7  # gripper: wrist -> fingertips
        base = math.degrees(math.atan2(y, x))  # J1: turn towards the point
        r = math.sqrt(x**2 + y**2)  # distance seen from above
        h = z + G - 60  # WRIST height above the shoulder (wrist is G above the point)
        d = math.sqrt(r**2 + h**2)  # straight line shoulder -> wrist
        if d > L1 + L2:  # too far
            print("too far:", round(d), "mm")  # say it
            return None  # and give up
        c = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)  # same triangle as before
        elbow = math.degrees(math.acos(c))  # J3: elbow bend
        a = math.atan2(r, h)  # direction to the wrist, from vertical
        b = math.atan2(L2 * math.sin(math.radians(elbow)), L1 + L2 * math.cos(math.radians(elbow)))  # tilt caused by the bent elbow
        shoulder = math.degrees(a - b)  # J2: shoulder lean
        wrist = 180 - shoulder - elbow  # J4: the rest up to 180 = pointing down
        if wrist > 76:  # J4 can't bend further than +76
            print("can't point down here, wrist would need", round(wrist), "deg")  # say it
            return None  # and give up
        return [base, shoulder, elbow, wrist]

    def go_down(self, viewer, x, y, z, seconds):  # fingertips to a point, gripper pointing down
        angles = self.angles_down(x, y, z)  # work out the angles
        if angles is not None:  # only if the point is reachable
            self.move_smooth(viewer, angles, seconds)  # and go there gently

    def angles_over(self, x, y, z):  # like angles_down, but the arm reaches over its own top, from the other side
        if z < self.min_z:  # below the safety floor?
            print("too low:", z, "mm, minimum is", self.min_z)  # say it
            return None  # and don't move
        L1 = 80  # upper arm: shoulder -> elbow
        L2 = 80  # forearm: elbow -> wrist (J4)
        G = 82.7  # gripper: wrist -> fingertips
        base = math.degrees(math.atan2(y, x)) + 180  # J1: turn the base the other way round
        if base > 180:  # more than half a turn?
            base = base - 360  # same direction, counted the short way
        if base > 160 or base < -160:  # J1 can't turn that far
            print("base can't turn to", round(base), "deg")  # say it
            return None  # and give up
        r = math.sqrt(x**2 + y**2)  # distance seen from above
        h = z + G - 60  # wrist height above the shoulder
        d = math.sqrt(r**2 + h**2)  # straight line shoulder -> wrist
        if d > L1 + L2:  # too far
            print("too far:", round(d), "mm")  # say it
            return None  # and give up
        c = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)  # same triangle as before
        elbow = math.degrees(math.acos(c))  # elbow bend
        a = math.atan2(r, h)  # direction to the wrist, from vertical
        b = math.atan2(L2 * math.sin(math.radians(elbow)), L1 + L2 * math.cos(math.radians(elbow)))  # tilt from the bent elbow
        shoulder = math.degrees(a - b)  # shoulder lean
        wrist = 180 - shoulder - elbow  # the rest up to pointing down
        if wrist > 90:  # on this side J4 can bend to -90
            print("can't point down here, wrist would need", round(-wrist), "deg")  # say it
            return None  # and give up
        return [base, -shoulder, -elbow, -wrist]  # mirror: lean and bend the other way

    def go_over(self, viewer, x, y, z, seconds):  # like go_down, but reaching over from the other side
        angles = self.angles_over(x, y, z)  # work out the angles
        if angles is not None:  # only if the point is reachable
            self.move_smooth(viewer, angles, seconds)  # and go there gently

    def angles_side(self, x, y, z):  # point in mm -> angles with the gripper pointing sideways (level)
        if z < self.min_z:  # below the safety floor?
            print("too low:", z, "mm, minimum is", self.min_z)  # say it
            return None  # and don't move
        L1 = 80  # upper arm: shoulder -> elbow
        L2 = 80  # forearm: elbow -> wrist (J4)
        G = 82.7  # gripper: wrist -> fingertips
        base = math.degrees(math.atan2(y, x))  # J1: turn towards the point
        r = math.sqrt(x**2 + y**2) - G  # WRIST distance from above (wrist is G closer than the point)
        h = z - 60  # wrist height above the shoulder (same height as the point)
        d = math.sqrt(r**2 + h**2)  # straight line shoulder -> wrist
        if d > L1 + L2:  # too far
            print("too far:", round(d), "mm")  # say it
            return None  # and give up
        c = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)  # same triangle as before
        elbow = math.degrees(math.acos(c))  # J3: elbow bend
        if elbow > 130:  # J3 can't bend more than 130
            print("too close for a level gripper, elbow would need", round(elbow), "deg")  # say it
            return None  # and give up
        a = math.atan2(r, h)  # direction to the wrist, from vertical
        b = math.atan2(L2 * math.sin(math.radians(elbow)), L1 + L2 * math.cos(math.radians(elbow)))  # tilt from the bent elbow
        shoulder = math.degrees(a - b)  # J2: shoulder lean
        wrist = 90 - shoulder - elbow  # J4: the rest up to 90 = pointing sideways
        if wrist < -90 or wrist > 76:  # J4 can only go from -90 to +76
            print("can't point sideways here, wrist would need", round(wrist), "deg")  # say it
            return None  # and give up
        return [base, shoulder, elbow, wrist]

    def go_side(self, viewer, x, y, z, seconds):  # fingertips to a point, gripper level
        angles = self.angles_side(x, y, z)  # work out the angles
        if angles is not None:  # only if the point is reachable
            self.move_smooth(viewer, angles, seconds)  # and go there gently

    def line_side(self, viewer, x, y, z_start, z_end, seconds):  # gripper level, straight up or down, one smooth move
        seconds = seconds / self.speed  # faster knob = less time for the move
        step_time = self.model.opt.timestep  # length of one simulation step
        steps = int(seconds / step_time)  # how many small moves
        for step in range(1, steps + 1):
            part = step / steps  # 0 -> 1: how far along the move we are
            ease = 3 * part**2 - 2 * part**3  # smooth start and stop, only once for the whole line
            z = z_start + (z_end - z_start) * ease  # height for this step
            angles = self.angles_side(x, y, z)  # angles for this height
            if angles is None:  # a point on the way can't be reached
                return  # stop here
            for i in range(4):
                self.move_joint(i, angles[i])  # move joint i there
            mujoco.mj_step(self.model, self.data)  # one step of physics
            viewer.sync()  # show it in the window
            time.sleep(step_time)  # real-time pace

    def take_photo(self, camera_name, file_name):  # picture from one of the model's cameras
        renderer = mujoco.Renderer(self.model, 480, 640)  # a small "film": 640 x 480 pixels
        renderer.update_scene(self.data, camera=camera_name)  # look through that camera
        picture = renderer.render()  # take it: rows x columns x 3 colours (red, green, blue)
        Image.fromarray(picture).save(file_name)  # save it as a png file
        renderer.close()  # free the film
        return picture  # give the picture back, we'll search it for colours later

    def find_green(self, picture):  # where is the green cube in the picture? gives [column, row] in pixels
        count = 0  # how many green pixels we found
        sum_col = 0  # all their columns added up
        sum_row = 0  # all their rows added up
        for row in range(480):  # every row of the picture, top to bottom
            for col in range(640):  # every pixel in that row, left to right
                red = int(picture[row][col][0])  # how much red (0-255)
                green = int(picture[row][col][1])  # how much green
                blue = int(picture[row][col][2])  # how much blue
                if green > 150 and red < 100 and blue < 100:  # lots of green, little of the rest = our cube
                    count = count + 1  # one more green pixel
                    sum_col = sum_col + col  # remember where it was
                    sum_row = sum_row + row
        if count == 0:  # nothing green at all
            print("no green cube in sight")  # say it
            return None  # and give up
        return [sum_col / count, sum_row / count]  # the middle of all green pixels

    def pixel_to_mm(self, col, row):  # pixel on the top camera picture -> point on the desk in mm
        mm_per_pixel = 1.0128  # camera is 43 cm up and sees about 1 mm per pixel
        x = 80 + (240 - row) * mm_per_pixel  # picture middle is x = 80, going up the picture = forward
        y = -10 - (col - 320) * mm_per_pixel  # picture middle is y = -10, going right = robot's right (-y)
        return [x, y]