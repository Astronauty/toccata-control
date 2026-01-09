# DEFINE GYM HAND FOR TRAINING

import mujoco
import numpy as np
import gymnasium as gym
from gymnasium.utils.env_checker import check_env

class HandEnv(gym.Env):

    def __init__(self):
        # Load MuJoCo Menagerie Shadow Right Hand model
        self.model = mujoco.MjModel.from_xml_path("shadow_hand/scene_right.xml")
        self.data = mujoco.MjData(self.model)

        # look up required ids
        self.thumb_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_thtip")
        # self.fingertip_ids = [
        #     mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_fftip"), # index
        #     mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_mftip"), # middle
        #     mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_rftip"), # ring
        #     mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_lftip") # pinky
        # ]
        self.middle_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_mftip"), # middle
        self.obj_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "object")
        self.target1_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "target1")
        self.target2_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "target2")

        # Define observation space (what agent uses to make decisions)
        self.joint_no = self.model.njnt - 1 # number of hand joints (for hand joint angles and velocities)
        obs_dim = self._get_obs().shape[0]
        self.observation_space = gym.spaces.Box(
            low = -np.inf,
            high = np.inf,
            shape = (obs_dim,),
            dtype = np.float32
        )

        # Define action space 
        # Box represents Cartesian product of n closed (ie inclusive) intervals 
        self.action_space = gym.spaces.Box(
            # use normalized action spaces between -1 and 1
            low = -1.0, high = 1.0,

            # set dimension of action vector RL agent will output
            shape = (self.model.nu,), # 1D array with self.model.nu: MuJoCo property for number of actuators in model
            dtype = np.float32
        )
        self.ctrl_low = self.model.actuator_ctrlrange[:, 0]
        self.ctrl_high = self.model.actuator_ctrlrange[:, 1]

        print(f"Environment initialized with no. of Actuators =", self.model.nu)

    def _get_obs(self):
        # Hand State (joint angles & velocities)
        hand_qpos = self.data.qpos[:self.joint_no]
        hand_qvel = self.data.qvel[:self.joint_no]

        # Calculate Relative positions (of fingertips wrt object target contact points)
        obj_target1 = self.data.site_xpos[self.target1_id]
        obj_target2 = self.data.site_xpos[self.target2_id]
        thumbtip_pos = self.data.site_xpos[self.thumb_id]
        # fingertip_pos = self.data.site_xpos[self.fingertip_ids]
        fingertip_pos = self.data.site_xpos[self.middle_id]
        thumb_rel = obj_target2 - thumbtip_pos
        fingertip_rel = (obj_target1 - fingertip_pos).flatten() # 1d
        # ^ site positions are defined wrt world body!

        # Object Height 
        obj_pos = self.data.xpos[self.obj_id]
        obj_height = [obj_pos[2]] # obj height wrt base 

        observation = np.concatenate([
            hand_qpos,  
            hand_qvel,
            thumb_rel,
            fingertip_rel,
            obj_height
        ]).astype(np.float32)

        return observation 
    
    def _get_info(self):
        return {
            "object_height": self.data.xpos[self.obj_id][2],
            "thumb_distance": np.linalg.norm(self.data.site_xpos[self.target2_id] - self.data.site_xpos[self.thumb_id]),        
            # "min_fingertip_distance": np.min(np.linalg.norm(self.data.site_xpos[self.fingertip_ids] - self.data.site_xpos[self.target2_id], axis=1))
            "middle_distance": np.linalg.norm(self.data.site_xpos[self.target1_id] - self.data.site_xpos[self.middle_id]),        

        }
    
    def reset(self, seed: int | None = None, options: dict | None = None): # by giving seed & options default values, they are now optional!
        super().reset(seed=seed) # to seed random number generator
        
        mujoco.mj_resetData(self.model, self.data)

        # step simulation to stabilize 
        for _ in range(10):
            mujoco.mj_step(self.model, self.data) 

        observation = self._get_obs()
        info = self._get_info()

        return observation, info

    def step(self, action):
        """ 1 timestep """
        # Scale action from [-1, 1] to actual control ranges
        scaled_action = self.ctrl_low + ((action + 1.0) * 0.5) * (self.ctrl_high - self.ctrl_low)
        scaled_action = np.clip(scaled_action, self.ctrl_low, self.ctrl_high) # just in case

        # Apply action & step simulation 
        self.data.ctrl[:] = scaled_action # [:] to actually write into the array
        mujoco.mj_step(self.model, self.data)

        # Compute reward
        reward = self._compute_reward()

        # Check termination condition
        obj_height = self.data.xpos[self.obj_id][2]
        terminated = obj_height > 0.2
        truncated = False # time limit

        # Get observation & info
        observation = self._get_obs()
        info = self._get_info()

        return observation, reward, terminated, truncated, info

    def _compute_reward(self):
        # TODO
        # norm of joint torques
        # barrier function for min normal contact force

        # (euclidean distance)**2 between fingertips and contact points on object
        info = self._get_info()
        thumb_elem = info["thumb_distance"] ** 2
        # fingertip_elem = info["min_fingertip_distance"] ** 2
        middle_elem = info["middle_distance"] ** 2

        # (euclidean distance)** 2 between target obj height and actual obj height
        obj_height = self.data.xpos[self.obj_id][2]
        height_elem = np.linalg.norm(obj_height - 0.2) ** 2

        # return thumb_elem + fingertip_elem + 2*height_elem
        return thumb_elem + middle_elem + 2*height_elem
    
gym.register(
    id = 'ShadowRightHandPickup-v0',
    entry_point = 'gym_hand_env:HandEnv',
    max_episode_steps = 1000
)

if __name__ == "__main__":
    # check that HandEnv follows Gymnasium's API
    check_env(HandEnv())