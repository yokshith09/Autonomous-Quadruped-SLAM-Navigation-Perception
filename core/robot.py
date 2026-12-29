import math
import random

FREQ = 6.5
HIP_AMP = 0.48
LEG_LIFT = 0.05   # was 0.025: swing legs scuffed and the body slid back in 18 % of 50 ms samples (gait_bench)
LEG_PLANT = -0.025
OMEGA = 2 * math.pi * FREQ
# Restored to match path_planning_nav.py / path_planning_nav_dstar.py.
# The current tree had these at SLOW_ANGLE=0.2 / HEADING_RATE=0.1, which is a
# 4x more aggressive turn-rate and switches to the fast turn gain at a much
# smaller heading error than either previous version used. apply_gait() itself
# is byte-identical across all three files -- this steering aggressiveness is
# what actually changed the perceived "gait".
SLOW_ANGLE = 0.30
# Largest yaw change per control step (20 Hz). steer_heading sets the body's yaw directly (simulation shortcut F23), so
# 0.18 rad/step spun the body at up to 206 deg/s: in live run 11 it swung 170 deg in 2 s beside Cylinder3 and swept its
# legs into it until wedged. 0.06 rad/step (about 69 deg/s) is a realistic turn rate for a small quadruped.
HEADING_RATE = 0.06

# Proprioceptive odometry model: body speed (m/s) vs. gait speed command, piecewise linear.
# Calibration knob, measured with ground truth (LEG_LIFT 0.05, 2026-11-12). 0.35 and 1.0: straight 20 s walks in
# `python -m evaluation.gait_bench --speed 0.35 0.75 1.0`. 0.75 (the walking command): live driving, where steering
# corrections cost speed; the straight-walk value (0.0824) overstated it by 4.3 % in live run 9 and doubled its ATE
# (replay: 38.9 cm, 21.2 cm with the live value). Re-measure after any change to the gait constants above.
GAIT_SPEED_CURVE = ((0.0, 0.0), (0.35, 0.0499), (0.75, 0.0790), (1.0, 0.0782))
GYRO_NOISE_RAD_S = math.radians(0.10)   # white noise on z-rate (MPU-6050 class)
GYRO_BIAS_RAD_S = math.radians(0.05)    # constant turn-on bias magnitude

ODOM_SCALE = 1.0  # floor calibration: walking speed depends on the floor (scene 1 vs the rescue floor differ ~1.5x at the
                  # same command). Set per scene from config/scenes/<scene>.json (evaluation/floor_calibration.py).


def gait_body_speed(speed_cmd):
    """Calibrated forward body speed for a gait speed command (reverse gait mirrors the forward curve)."""
    s = min(abs(speed_cmd), GAIT_SPEED_CURVE[-1][0])
    for (s0, v0), (s1, v1) in zip(GAIT_SPEED_CURVE, GAIT_SPEED_CURVE[1:]):
        if s <= s1:
            return ODOM_SCALE * math.copysign(v0 + (v1 - v0) * (s - s0) / (s1 - s0), speed_cmd)
    return ODOM_SCALE * math.copysign(GAIT_SPEED_CURVE[-1][1], speed_cmd)


def norm_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

class LizardRobot:
    def __init__(self, sim):
        self.sim = sim
        try:
            self.base = sim.getObject('/Base')
            self.fh = sim.getObject('/Base/FrontJoint')
            self.bh = sim.getObject('/Base/BackJoint')
            self.fl = sim.getObject('/Base/FrontJoint/FrontLink/FrontLeftJoint')
            self.fr = sim.getObject('/Base/FrontJoint/FrontLink/FrontRightJoint')
            self.bl = sim.getObject('/Base/BackJoint/BackLink/BackLeftJoint')
            self.br = sim.getObject('/Base/BackJoint/BackLink/BackRightJoint')
        except Exception:
            # Fallback for original LIZARD.ttt scene
            self.base = sim.getObject('/Back_joint')
            self.fh = sim.getObject('/Front_joint')
            self.bh = sim.getObject('/Back_joint')
            self.fl = sim.getObject('/FL_joint')
            self.fr = sim.getObject('/FR_joint')
            self.bl = sim.getObject('/BL_joint')
            self.br = sim.getObject('/BR_joint')

        # Color robot base for distinct 3D visual clarity (Electric Orange/Cyan)
        try:
            self.sim.setShapeColor(self.base, None, self.sim.colorcomponent_ambient_diffuse, [1.0, 0.4, 0.0])
        except Exception:
            pass

        self.last_odom_lateral = 0.0
        self._rng = random.Random(0)
        self._gyro_bias = self._rng.choice((-1.0, 1.0)) * GYRO_BIAS_RAD_S
        self._prev_gyro_yaw = None

    def get_odometry_imu_delta(self, dt: float, speed_cmd: float):
        """Return (forward_m, dyaw_rad) from commanded gait kinematics and a noisy simulated gyro.

        Position is never read from the simulator: forward motion is dead-reckoned from the gait
        command (foot slip unmodelled, as on the real robot). The gyro is simulated from the
        per-step body rotation (the only quantity a physical gyro senses) plus bias and noise.
        """
        dt = max(0.0, min(dt, 0.25))
        d_fwd = gait_body_speed(speed_cmd) * dt
        self.last_odom_lateral = 0.0
        try:
            yaw = self.sim.getObjectOrientation(self.base, self.sim.handle_world)[2]
        except Exception:
            return d_fwd, 0.0
        if self._prev_gyro_yaw is None:
            self._prev_gyro_yaw = yaw
            return d_fwd, 0.0
        true_dyaw = norm_angle(yaw - self._prev_gyro_yaw)
        self._prev_gyro_yaw = yaw
        noise = (self._gyro_bias + self._rng.gauss(0.0, GYRO_NOISE_RAD_S)) * dt
        return d_fwd, true_dyaw + noise

    def setup_contact_check(self):
        """Scoring only (the robot never reads it): geometric contact between any robot part and any scene shape other
        than the floor, through CoppeliaSim's collision check (~1 ms). Option 1: the collections override each shape's
        collidable flag (scoring only; physics uses 'respondable'). Without it only the Kinect of the robot and 39 of 82
        scene 1 shapes were checked, so no leg or body contact could ever be counted (live positive test 2026-12-30)."""
        sim = self.sim
        parts = set(sim.getObjectsInTree(self.base, sim.handle_all, 0))
        self._robot_coll = sim.createCollection(1)
        sim.addItemToCollection(self._robot_coll, sim.handle_tree, self.base, 0)
        self._env_coll = sim.createCollection(1)
        for h in sim.getObjectsInTree(sim.handle_scene, sim.object_shape_type, 0):
            if h not in parts and "floor" not in sim.getObjectAlias(h, 2).lower():
                sim.addItemToCollection(self._env_coll, sim.handle_single, h, 0)

    def contact(self):
        """Alias of the scene shape the robot touches now, else None."""
        hit, pair = self.sim.checkCollision(self._robot_coll, self._env_coll)
        return self.sim.getObjectAlias(pair[1], 2) if hit else None

    def get_pose(self):
        p = self.sim.getObjectPosition(self.base, self.sim.handle_world)
        o = self.sim.getObjectOrientation(self.base, self.sim.handle_world)
        # The gait physically walks in the opposite direction from CoppeliaSim o[2].
        # Flip by pi so 'heading' = actual forward walking direction.
        heading = norm_angle(o[2] + math.pi)
        return p[0], p[1], heading, o

    def steer_heading(self, orient, current_heading, desired_heading, step_count=0):
        err = norm_angle(desired_heading - current_heading)
        if abs(err) < 0.03:
            correction = 0
        else:
            gain = 0.55 if abs(err) > SLOW_ANGLE else 0.35
            correction = max(-HEADING_RATE, min(HEADING_RATE, err * gain))
        
        new_gamma = orient[2] + correction
        
        # BUG #4 FIX: Do not silently swallow exceptions here.
        try:
            self.sim.setObjectOrientation(self.base, [orient[0], orient[1], new_gamma], self.sim.handle_world)
        except Exception as e:
            print(f"  [ERROR] steer_heading failed: {e}")

        return abs(err)

    def apply_gait(self, t, speed):
        freq_mod = 0.6 + 0.4 * speed
        wt = OMEGA * freq_mod * t
        s_wt = math.sin(wt)
        c_wt = math.cos(wt)
        
        f_hip = -HIP_AMP * speed * s_wt
        b_hip = -HIP_AMP * speed * math.sin(wt + math.pi)
        
        la = max(0.0, c_wt)
        lb = max(0.0, -c_wt)
        sa = la**2 * (3 - 2 * la)
        sb = lb**2 * (3 - 2 * lb)
        
        try:
            self.sim.setJointTargetPosition(self.fh, f_hip)
            self.sim.setJointTargetPosition(self.bh, b_hip)
            self.sim.setJointTargetPosition(self.fl, LEG_PLANT + (LEG_LIFT - LEG_PLANT) * sa)
            self.sim.setJointTargetPosition(self.fr, LEG_PLANT + (LEG_LIFT - LEG_PLANT) * sb)
            self.sim.setJointTargetPosition(self.bl, LEG_PLANT + (LEG_LIFT - LEG_PLANT) * sb)
            self.sim.setJointTargetPosition(self.br, LEG_PLANT + (LEG_LIFT - LEG_PLANT) * sa)
        except Exception as e:
            print(f"  [ERROR] apply_gait failed: {e}")


    def leg_load(self):
        """|torque| on the front hip joint: the motor-current equivalent of a legged robot's proprioception.
        Measured with evaluation/stall_probe.py: normalised by the gait command it is at most 0.0097 while walking
        freely and at least 0.0222 while the body is blocked by a wall, at every command from 0.35 to 1.0."""
        return abs(self.sim.getJointForce(self.fh))

    def body_up(self):
        """z component of the body's up vector: 1 upright, 0 on its side, -1 upside down. The attitude an IMU gives from
        gravity on a real robot (no position involved)."""
        return self.sim.getObjectMatrix(self.base, self.sim.handle_world)[10]

    def stop_motors(self):
        for jh in [self.fh, self.bh, self.fl, self.fr, self.bl, self.br]:
            try:
                self.sim.setJointTargetPosition(jh, 0)
            except Exception:
                pass


def patch_coppelasim_scripts(sim):
    print("\n  ========================================")
    print("  COPPELIASIM LUA SCRIPT PATCHING")
    print("  ========================================")
    
    # 1. Patch the Kinect depth camera parent script
    try:
        kinect = sim.getObject('/Kinect_camera_support/kinect')
        # Empty script text disables it
        sim.createScript(sim.scripttype_childscript, "-- patched", kinect, 'patched_kinect')
        print("  [OK] Patched child script on `/Kinect_camera_support/kinect`")
    except Exception as e:
        print(f"  [WARN] Could not patch `/Kinect_camera_support/kinect`: {e}")
        
    # 2. Patch the depth camera specifically
    try:
        depth_cam = sim.getObject('/Kinect_camera_support/kinect/kinect_joint/kinect_body/kinect_depth')
        sim.createScript(sim.scripttype_childscript, "-- patched", depth_cam, 'patched_depth')
        print("  [OK] Patched script on `kinect_depth`")
    except Exception:
        try:
            depth_cam = sim.getObject('kinect_depth')
            sim.createScript(sim.scripttype_childscript, "-- patched", depth_cam, 'patched_depth')
            print("  [OK] Patched script on `kinect_depth`")
        except Exception as e:
            print(f"  [WARN] Could not patch `kinect_depth`: {e}")
            
    print("  ========================================\n")
    
    # script creates/configures the dynamic joint motors.  Disabling it leaves
    # remote target-position commands succeeding but the robot physically
    # stationary, which made this look like a planning or SLAM failure.
    print("  [OK] Preserved `/Base` dynamics/control script for locomotion")
