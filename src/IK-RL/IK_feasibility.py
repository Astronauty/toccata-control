# VISUALIZE AND CHECK COLLISION FEASIBILITY USING INVERSE KINEMATICS

import mujoco
from mujoco import viewer
from scipy.optimize import minimize 
import numpy as np

class IK():
    # constructor: runs when class is instantiated
    def __init__(self):
        # Initialize MuJoCo hand model 
        self.model = mujoco.MjModel.from_xml_path("shadow_hand/scene_right.xml")
        self.data = mujoco.MjData(self.model)

        # Get Fingertip Site IDs
        self.thumb_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_thtip")
        self.middle_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rh_mftip")

        # Get Object Contact Site IDs
        self.target1_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "target1")
        self.target2_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "target2")

        # Number of Joints (subtract one to subtract object freejoint)
        # freejoint is 6dof unactuated joint
        self.n = self.model.njnt - 1

        # Joint Angle Bounds
        self.bounds = self.model.jnt_range[0:self.n]

    # O B J E C T I V E     F U N C T I O N
        # input: joint angles (x: 1D array with shape (n,))
        # output: sum of (euclidean distance)**2 between each fingertip and corr contact sites
    def f(self, x):
        # reset and get target positions
        mujoco.mj_resetData(self.model, self.data)
        target1_pos = self.data.site_xpos[self.target1_id]
        target2_pos = self.data.site_xpos[self.target2_id]

        # set joint angles 
        self.data.qpos[0:self.n] = x
        mujoco.mj_forward(self.model, self.data)

        # forward kinematics: get fingertip positions
        thumbtip_pos = self.data.site_xpos[self.thumb_id]
        middletip_pos = self.data.site_xpos[self.middle_id]

        return np.linalg.norm(target2_pos-thumbtip_pos)**2 + np.linalg.norm(target1_pos-middletip_pos)**2
    
    # S O L U T I O N       S E A R C H E R
    # Prints all Reasonable Solutions (i.e. hand not colliding with object)
    # given different combinations of initial wrist joint angles 
    def find_sol(self):
        print("S O L U T I O N S")
        # TODO: change the below 4 lines to change initial condition search bounds and step
        wrj2_bound = self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ2")]
        wrj1_bound = self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ1")]
        for wrj2 in np.linspace(wrj2_bound[0], wrj2_bound[1], 5):
            for wrj1 in np.linspace(wrj1_bound[0], wrj1_bound[1], 5):
                # Reset
                mujoco.mj_resetData(self.model, self.data)

                # Set Initial Wrist Joint Angles in Mujoco
                self.model.qpos0[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ2")] = wrj2
                self.model.qpos0[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ1")] = wrj1

                # Get Initial Hand Joint Angles
                x0 = self.model.qpos0[0:self.n]

                # Inverse Kinematics magik!
                # TODO: change/comment/uncomment IK method & settings as needed
                # SLSQP
                result = minimize(self.f, x0=x0, bounds=self.bounds, method='SLSQP', tol=1e-9, options={'disp': False})
                # trust-constr (verbose)
                # result = minimize(self.f, x0=x0, bounds=self.bounds, method='trust-constr', tol=1e-6, options={'gtol': 1e-9, 'xtol': 1e-9, 'verbose': 0})
                # print(result)
                # the lower the objective value returned by result.fun, the closer the solution is to satisfying desired end-effector positions

                # Move Hand to Solution Position
                self.data.qpos[0:self.n] = result.x
                mujoco.mj_forward(self.model, self.data)

                # Check for Collision
                # TODO: contact.dist threshold can be adjusted as needed
                collision = False
                # Iterate through each Contact/Collision
                for i in range(self.data.ncon):
                    contact = self.data.contact[i] 
                    body1 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, self.model.geom_bodyid[contact.geom1])
                    body2 = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, self.model.geom_bodyid[contact.geom2])
                    # Be less forgiving if thumb or middle finger distal not involved in collision 
                    if ((not body1.endswith("mfdistal")) and (not body2.endswith("mfdistal"))
                        and (not body1.endswith("thdistal")) and (not body2.endswith("thdistal"))):
                        if contact.dist < -0.001:
                            collision = True
                            break
                    # Be more forgiving if thumb or middle finger distal colliding (assumedly with object to make contact)
                    # but also don't want it to go into object so much...
                    elif contact.dist < -0.005:
                        collision = True
                        break   

                if not collision:
                    print(f"wrj2: {wrj2:.3f}, wrj1: {wrj1:.3f}, objective met: {result.fun:.6f}")
        print("-")
    
    # S O L U T I O N      V I S U A L I Z E R
    def run_sol(self, wrj1, wrj2):
        # Set Initial Wrist Joint Angles in Mujcoco
        self.model.qpos0[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ2")] = wrj2
        self.model.qpos0[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "rh_WRJ1")] = wrj1

        # Get Initial Hand Joint Angles
        x0 = self.model.qpos0[0:self.n]

        # Inverse Kinematics magik!
        # TODO: change/comment/uncomment IK method & settings as needed
        result = minimize(self.f, x0=x0, bounds=self.bounds, method='SLSQP', tol=1e-9)
        # result = minimize(f, x0=x0, bounds=bounds, method='trust-constr', tol=1e-9)

        # Set Joint Angles to Result to Print Contacts 
        print("S O L U T I O N     C O N T A C T S")
        self.data.qpos[0:self.n] = result.x
        mujoco.mj_forward(self.model, self.data)
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            if contact.dist < 0:
                print(f"Contact {i}: dist={contact.dist:.3f}, body1={mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, self.model.geom_bodyid[contact.geom1])} ({contact.geom1}), body2={mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, self.model.geom_bodyid[contact.geom2])} ({contact.geom2}), pos={np.round(contact.pos, 2)}")

        # Reset before Visualizing 
        mujoco.mj_resetData(self.model, self.data)

        # Visualize Result
        with viewer.launch_passive(self.model, self.data) as v:
            while v.is_running():
                # Keep hand frozen at IK solution
                self.data.qpos[0:self.n] = result.x
                mujoco.mj_forward(self.model, self.data)
                # mujoco.mj_step(model, data)
                v.sync()

if __name__ == "__main__":
    ik = IK()
    ik.find_sol()
    # TODO: to change inputs (initial conditions) according to find_sol outputs
    ik.run_sol(0.175, 0.489) # visualizer 