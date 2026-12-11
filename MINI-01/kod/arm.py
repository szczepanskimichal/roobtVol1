import math
import time
import mujoco

class Arm: #my robot as 1 object
    def __init__(self): #run once when the object is created
        self.model = mujoco.MjModel.from_xml_path("model/scene.xml") #load the model from xml file
        self.data = mujoco.MjData(self.model) #create a data object to hold the state of the simulation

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
        start = []                                     # angles now, in degrees
        for i in range(4):
            start.append(math.degrees(self.data.ctrl[i]))
        for step in range(1, 51):                      # 50 small moves
            for i in range(4):
                angle = start[i] + (angles_deg[i] - start[i]) * step / 50
                self.move_joint(i, angle)              # tiny jump
            self.wait(viewer, seconds / 50)            # let it get there
            