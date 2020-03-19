# Dynamics modeling using RBDL library and design of a gravity compensation controller

Written by Farid Tavakol

This example demonstrates the derivation of the dynamics model of a serial robot using the RBDL library and the implementation of a gravity compensation controller in the AMBF simulator. For this example, we will use the KUKA lbr model as our test case but the same procedure can be used for other serial manipulators. Also, the RBDL library can be used for closed chain manipulators such as the dVRK MTM and PSM but it requires additional steps when creating the robot’s description in the RBDL. It is worth mentioning that the RBDL library is originally written as a C++ library but is also available as a python library using a python wrapper. In this example, we will use the python wrapper for the RBDL. The RBDL library can be accessed using [this](https://github.com/ORB-HD/rbdl-orb) link.


We will first start off by describing the robot's model in the RBDL and then proceed to the design of the gravity compensation controller in the AMBF. So, we would need two files, where in the first file we use RBDL to derive the dynamics of the robot, and in the second file, we implement the gravity compensation controller and visualize the robot in the AMBF.     

For describing the robot's model in the RBDL, we use rbdl, numpy, and yaml libraries.  

```python   

import numpy as np 

import rbdl 

import yaml 

```   

RBDL needs the information regarding the center of mass, mass, parent distance, the inertia, and the rotation axis for each link of the robot in order to derive the dynamics model. All those information are accessible through the robot's description file (YAML). For deriving the inertia of each link simply use the`get_inertia` command to access the values of inertia for each link.   

```python 

# Create a body for a given mass, center of mass, and inertia 

# the CoM 
# mass of each link of the robot in here we are considering value one #for all of the links (these values should # match the mass values in the yaml file for the robot. 

mass_arr = [[1],[1],[1],[1],[1],[1],[1],[1]]
mass_arr = np.array(mass_arr)  

  

# Get the distance vector between two adjacent bodies 

# The location of the joints with respect to the previous links frame. These values are directly taken from the yaml file in Joints>parent pivot. 

parent_dist = [[0.0,0.0,0.0],[0.0,0.0,0.103],[0.0,0.013,0.209],[0.0,-0.194,-0.009],[0.0,-0.013,0.202],[-0.002,0.202,-0.008],[0.002,-0.052,0.204],[-0.003,-0.05,0.053]] 

parent_dist = np.array(parent_dist) 

  

# create the COM for the bodies 

# In the yaml file the center of mass of each link is described in the local coordinate frame. However, the orientation and possibly the position  

# of that frame maybe different than the frame in which your link's joint frame is described in the RBDL. So, you have to find and define the COM w.r.t 

#the frame in which you described your model in the RBDL. The best way to do this is to open your model in the Blender software and campare your local frame 

# with the RBDL frame and find the corresponding values for the COM. 

com_pos = [[0.001,0,0.06],[0.0,-0.017,0.134],[0.0,-0.074,0.009],[0.0, 0.017, 0.134],[-0.001,0.081,0.008],[0.0,-0.017,0.129],[0.0,0.007,0.068],[0.006,0.0,0.015]]# 

com_pos = np.array(com_pos) 

  

# create the inertia for the bodies 

inertia = [[0.01,0.01,0.01],[0.00815814, 0.007363868, 0.003293455],[0.00812252, 0.00329668, 0.00733904],[0.008159,0.007421,0.00330],[0.0081471,0.003297,0.0073715],[0.0077265,0.006950,0.00329],[0.002983,0.003299,0.003146],[0.000651,0.0006512,0.001120]] # 

inertia = np.array(inertia) # 8x3 

  

  

# Create a joint from joint type The revolute joint can be selected(X,Y,Z) 

# can be selected to define the axis of rotation 

joint_rot_z = rbdl.Joint.fromJointType ("JointTypeRevoluteZ") 

joint_fixed= rbdl.Joint.fromJointType ("JointTypeFixed") #for the base and the first link 

# Function to get type of joint 

# J_type = [['JointTypeFixed']] 

# J_type = [['JointTypeRevoluteZ']]  

# J_type = np.array(J_type) 

``` 