import math
import time
import coppeliasim_zmqremoteapi_client as zmq  

# ---------------- Arm parameters ----------------
# Link lengths (meters)
L1 = 0.1  # Shoulder to elbow
L2 = 0.1  # Elbow to wrist
L3 = 0.1  # Wrist to end-effector (straight extension)

# Joint names in CoppeliaSim (adjust to your model)
JOINT_NAMES = [
    '/shoulder_joint',  # rotates up/down
    '/elbow_joint',     # rotates up/down
    '/wrist_joint'      # rotates up/down
]

# ---------------- IK Function ----------------
def ik_3d(x, y, z, elbow_up=True):
    """
    Inverse kinematics for a simple 3DOF arm in 3D space.
    Returns joint angles: [base, shoulder, elbow]
    """
    # Base rotation angle (yaw)
    theta0 = math.atan2(y, x)

    # Transform target into arm's 2D plane (XZ after base rotation)
    r = math.sqrt(x**2 + y**2)  
    z_eff = z
    x2d = r
    z2d = z_eff

    # Wrist position in 2D
    xw = x2d - L3
    zw = z2d

    # Solve for elbow (theta2)
    r2 = xw**2 + zw**2  
    c2 = (r2 - L1**2 - L2**2) / (2 * L1 * L2)
    c2 = max(-1.0, min(1.0, c2))  # clamp
    s2 = math.sqrt(1 - c2**2)
    if not elbow_up:
        s2 = -s2
    theta2 = math.atan2(s2, c2)

    # Solve for shoulder (theta1)
    k1 = L1 + L2 * c2
    k2 = L2 * s2
    theta1 = math.atan2(zw, xw) - math.atan2(k2, k1)

    return [theta0, theta1, theta2]

# ---------------- Helpers ----------------
def get_joint_handles(sim, names):
    return [sim.getObject(name) for name in names]

def move_to_position(sim, joints, target_angles, duration=2.0, steps=100):
    current = [sim.getJointPosition(h) for h in joints]
    for i in range(1, steps+1):
        alpha = i/steps
        q = [(1-alpha)*c + alpha*t for c, t in zip(current, target_angles)]
        for h, val in zip(joints, q):
            sim.setJointTargetPosition(h, val)
        sim.step()
        time.sleep(duration/steps)

# ---------------- Main ----------------
if __name__ == "__main__":  
    # Connect to CoppeliaSim
    client = zmq.RemoteAPIClient()
    sim = client.getObject('sim')

    joints = get_joint_handles(sim, JOINT_NAMES)

    sim.setStepping(True)
    sim.startSimulation()

    try:
        # ---------- USER INPUT: Desired 3D Position ----------
        x_des, y_des, z_des = 0.19366, 0.00596, 0.0651
 # in meters (adjust as needed)

        # Solve IK
        target_angles = ik_3d(x_des, y_des, z_des, elbow_up=True)

        print("Moving to pose (x=%.2f, y=%.2f, z=%.2f)" % (x_des, y_des, z_des))
        print("Target joint angles (deg):", [round(math.degrees(q), 1) for q in target_angles])

        # Move robot
        move_to_position(sim, joints, target_angles, duration=3.0)

       

    finally:
        sim.wait(1000)
        sim.stopSimulation()
        print("Reached target.")
