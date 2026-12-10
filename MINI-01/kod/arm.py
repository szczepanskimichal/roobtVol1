import math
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