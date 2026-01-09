# VISUALIZE FINAL PPO MODEL AFTER TRAINING

import mujoco
import torch
from ppo_continuous_action import Agent
from gym_hand_env import HandEnv

# LOAD HAND ENVIRONMENT
env = HandEnv()
class HandEnvs: # to match expected argument for Agent class
    def __init__(self, env):
        self.single_observation_space = env.observation_space
        self.single_action_space = env.action_space
envs = HandEnvs(env)

# LOAD AGENT
agent_path = "runs/ShadowRightHandPickup-v0__ppo_continuous_action__1__1767252693/ppo_continuous_action.cleanrl_model"
agent = Agent(envs)
agent.load_state_dict(torch.load(agent_path))
agent.eval() # set to eval and not training mode 

# RESET ENVIRONMENT
obs, info = env.reset()

# SET UP VIDEO RECORDING
import imageio
vid_frames = []
# ctx = mujoco.GLContext(max_height=480, max_width=640)
# ctx.make_current()

# VISUALIZE
with mujoco.Renderer(env.model, height=480, width=640) as renderer:
    for step in range(1000):
        with torch.no_grad(): # disable gradient computation for all operations within scope 
            # convert obs into PyTorch tensor and changes shape from (length,) to (1, length)
            # creates a batch dimension of batch size 1
            obs_tensor = torch.FloatTensor(obs).unsqueeze(0)

            # get action from trained policy 
            action_tensor, _, _, _ = agent.get_action_and_value(obs_tensor)
            action = action_tensor.cpu().numpy()[0]  # move tensor from GPU to CPU to convert back to numpy and remove batch dimension 

        # step environment
        obs, reward, terminated, truncated, info = env.step(action)

        # render frame 
        renderer.update_scene(env.data)
        frame = renderer.render()
        vid_frames.append(frame)

        if terminated or truncated:
            obs, info = env.reset()
            print(f"Agent did it! Object height: {info.get('object_height', -1):.3f}")
            break 

# episode time ran out, termination condition not fulfilled
print(f"Agent gave it a go! Object height: {info.get('object_height', -1):.3f}")

import matplotlib.pyplot as plt
plt.imshow(vid_frames[1])

# save video
with imageio.get_writer('trained_policy.mp4', fps=30) as writer:
    for f in vid_frames:
        writer.append_data(f)
    writer.close()
print("video saved!")
