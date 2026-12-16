import math
import time
import mujoco

class Arm: #my robot as 1 object
    def __init__(self): #run once when the object is created
        self.model = mujoco.MjModel.from_xml_path("model/scene.xml") #load the model from xml file
        self.data = mujoco.MjData(self.model) #create a data object to hold the state of the simulation
        self.speed = 1.0  # speed knob: 1 = normal, 2 = twice as fast, 0.5 = half
    
    def print_joints(self): #print the names of the joints in the model
        for i in range(self.model.njnt):
            name = self.model.joint(i).name
            print(i, name)

    def move_joint(self, number, angle_deg):
        radians = math.radians(angle_deg) #convert degrees to radians
        self.data.ctrl[number] = radians #set the control input for the joint to the desired angle in radians

    def wait(self, viewer, seconds):
        step_time = self.model.opt.timestep #get the time step of the simulation
        steps = int(seconds / step_time) #calculate the number of steps to wait
        for i in range(steps):
            mujoco.mj_step(self.model, self.data) #step the simulation forward
            viewer.sync() #update the viewer with the new state of the simulation
            time.sleep(step_time) #wait for the time step duration

    def open_gripper(self):        # open the fingers
        self.data.ctrl[4] = 0.007  # motor 4 = gripper, 7 mm per finger

    def close_gripper(self):       # close the fingers
        self.data.ctrl[4] = 0.0    # 0 = fully closed

    def move_smooth(self, viewer, angles_deg, seconds):  # move joints 0-3 gently
        seconds = seconds / self.speed  # faster knob = less time for the move
        start = []                                     # angles now, in degrees
        for i in range(4):
            start.append(math.degrees(self.data.ctrl[i]))
        step_time = self.model.opt.timestep
        steps = int(seconds / step_time)                      # how many small moves
        for step in range(1, steps + 1):                      # 50 small moves
            part =step/steps
            ease = 3*part**2 - 2*part**3                               # smooth easing function
            for i in range(4):
                angle = start[i] + (angles_deg[i] - start[i]) * ease  # linear interpolation
                self.move_joint(i, angle)                              # move joint i to the new angle
            mujoco.mj_step(self.model, self.data)                     # step the simulation
            viewer.sync()                                             # update the viewer
            time.sleep(step_time)                                         # wait for the time step duration

    def angles_for(self, x, y, z):              # point in mm -> 4 angles in degrees
        L1 = 80                                 # upper arm: shoulder -> elbow
        L2 = 162.7                              # forearm + gripper: elbow -> fingertips
        base = math.degrees(math.atan2(y, x))   # J1: turn towards the point
        r = math.sqrt(x**2 + y**2)              # how far the point is, seen from above
        h = z - 60                              # height above the shoulder (shoulder is 60 mm up)
        d = math.sqrt(r**2 + h**2)              # straight line shoulder -> point
        if d > L1 + L2:                         # too far, the arm can't reach
            print("too far:", round(d), "mm")   # say it
            return None                         # and give up
        c = (d**2 - L1**2 - L2**2) / (2 * L1 * L2)   # cosine of the elbow angle
        elbow = math.degrees(math.acos(c))      # J3: elbow bend
        a = math.atan2(r, h)                    # direction to the point, from vertical
        b = math.atan2(L2 * math.sin(math.radians(elbow)), L1 + L2 * math.cos(math.radians(elbow)))  # tilt caused by the bent elbow
        shoulder = math.degrees(a - b)          # J2: shoulder lean
        return [base, shoulder, elbow, 0]       # wrist straight

    def go_to(self, viewer, x, y, z, seconds):  # drive the fingertips to a point
        angles = self.angles_for(x, y, z)       # work out the angles
        if angles is not None:                  # only if the point is reachable
            self.move_smooth(viewer, angles, seconds)  # and go there gently