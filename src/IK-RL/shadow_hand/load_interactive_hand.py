# LOAD INTERACTIVE MUJOCO VIEWER

import mujoco
from mujoco import viewer

# Load Model
model = mujoco.MjModel.from_xml_path("scene_right.xml")
data = mujoco.MjData(model)

# Set Initial Conditions
mujoco.mj_resetData(model, data)

# Set offscreen render resolution
model.vis.global_.offwidth = 640
model.vis.global_.offheight = 480

# Initialize renderer
renderer = mujoco.Renderer(model, height=480, width=640)

# Step simulation 
mujoco.mj_step(model, data)

# Render
renderer.update_scene(data)
frame = renderer.render()

# Launch interactive viewer
viewer.launch(model, data)