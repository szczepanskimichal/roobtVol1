"""MINI-01 simulation in MuJoCo.

Mac:   pip install mujoco numpy
       mjpython sim.py --demo pen        (the viewer on macOS needs `mjpython`)
       mjpython sim.py --demo heart
       mjpython sim.py --demo range
       mjpython sim.py --demo all
Any OS without a window:  python sim.py --demo all --headless

The model uses the real motor limits: output torque and speed of each joint
come from the 28BYJ-48 / 24BYJ48 data and the printed gear ratios, so if a
move is too heavy the joint stalls (lags behind) just like the real stepper.
"""
import argparse, json, math, os, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
META = json.load(open(os.path.join(HERE, "robot_meta.json")))
ARM = ["joint1", "joint2", "joint3", "joint4"]
SPEED = np.array([META["speed_rad_s"][j] for j in ARM])
GRIP_OPEN, GRIP_CLOSED = 0.010, 0.0
TOOL_Z = META["tool_z"]


class Arm:
    def __init__(self, viewer=None):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "scene.xml"))
        self.d = mujoco.MjData(self.m)
        self.ik_d = mujoco.MjData(self.m)
        self.viewer = viewer
        self.qadr = [self.m.joint(j).qposadr[0] for j in ARM]
        self.lo = np.array([self.m.joint(j).range[0] for j in ARM])
        self.hi = np.array([self.m.joint(j).range[1] for j in ARM])
        self.target = np.zeros(4)
        self.grip = GRIP_OPEN
        self.trace = []
        self.max_lag = np.zeros(4)
        self.extra_tip = 0.0          # pen length below the tool centre when drawing

    # ---------------------------------------------------------------- basics
    def q(self):
        return np.array([self.d.qpos[a] for a in self.qadr])

    def set_q(self, q):
        for a, v in zip(self.qadr, q):
            self.d.qpos[a] = v
        self.target = np.array(q, float)
        self.d.ctrl[:4] = self.target
        mujoco.mj_forward(self.m, self.d)

    def tool_point(self, data, extra=0.0):
        site = data.site("tool0")
        R = site.xmat.reshape(3, 3)
        off = R @ np.asarray(extra, float) if np.ndim(extra) else R[:, 2] * extra
        return site.xpos + off, R

    def step(self, n=1):
        for _ in range(n):
            self.d.ctrl[:4] = self.target
            self.d.ctrl[4] = self.grip
            mujoco.mj_step(self.m, self.d)
            self.max_lag = np.maximum(self.max_lag, np.abs(self.q() - self.target))
            self._record()
        if self.viewer is not None:
            self.viewer.sync()
            time.sleep(max(0.0, self.m.opt.timestep * n - 0.0005))

    def _record(self):
        if self.extra_tip <= 0:
            return
        tip = self.d.site("marker_tip").xpos.copy()
        if tip[2] < 0.0035 and (not self.trace or np.linalg.norm(tip - self.trace[-1]) > 0.0008):
            self.trace.append(tip)
            self._draw_trace()

    def _draw_trace(self):
        if self.viewer is None or len(self.trace) < 2:
            return
        scn = self.viewer.user_scn
        if scn.ngeom >= scn.maxgeom:
            return
        a, b = self.trace[-2], self.trace[-1]
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.array([0.85, 0.1, 0.15, 1], np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0008, a + [0, 0, 0.0012], b + [0, 0, 0.0012])
        scn.ngeom += 1

    # ---------------------------------------------------------------- motion
    def move_joints(self, q_goal, settle=0.25):
        """Joint move at the real motor speeds (all joints arrive together)."""
        q_goal = np.clip(np.array(q_goal, float), self.lo, self.hi)
        start = self.target.copy()
        T = max(0.05, float(np.max(np.abs(q_goal - start) / SPEED)))
        steps = int(T / self.m.opt.timestep)
        for k in range(1, steps + 1, 10):
            s = k / steps
            s = s * s * (3 - 2 * s)
            self.target = start + (q_goal - start) * s
            self.step(10)
        self.target = q_goal
        self.step(int(settle / self.m.opt.timestep))

    def gripper(self, value, t=0.8):
        """SG90 moves the fingers in about 0.3 s; the position target is ramped."""
        start = self.grip
        n = int(0.3 / self.m.opt.timestep)
        for k in range(1, n + 1, 5):
            self.grip = start + (value - start) * k / n
            self.step(5)
        self.grip = value
        self.step(int(t / self.m.opt.timestep))

    def ik(self, pos, q0=None, extra=0.0, axis=None, w_axis=0.08, iters=300, use_j4=False):
        """Damped least squares IK for the tool point (+ optional tool direction)."""
        d = self.ik_d
        q = np.array(self.q() if q0 is None else q0, float)
        sid = self.m.site("tool0").id
        for _ in range(iters):
            for a, v in zip(self.qadr, q):
                d.qpos[a] = v
            mujoco.mj_kinematics(self.m, d)
            mujoco.mj_comPos(self.m, d)
            p, R = self.tool_point(d, extra)
            err = [pos - p]
            jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
            mujoco.mj_jac(self.m, d, jp, jr, p, self.m.site_bodyid[sid])
            cols = [self.m.joint(j).dofadr[0] for j in (ARM if use_j4 else ARM[:3])]
            Jm = [jp[:, cols]]
            if axis is not None:
                z = R[:, 2]
                err.append(w_axis * (np.array(axis) - z))
                Jm.append(w_axis * -np.cross(z, jr[:, cols].T).T)
            e = np.concatenate(err); Jt = np.vstack(Jm)
            if np.linalg.norm(e[:3]) < 2e-4 and (axis is None or np.linalg.norm(e[3:]) < 0.02):
                break
            lam = 1e-4
            dq = Jt.T @ np.linalg.solve(Jt @ Jt.T + lam * np.eye(len(e)), e)
            q[:len(dq)] += 0.6 * dq
            q = np.clip(q, self.lo, self.hi)
        return q, float(np.linalg.norm(e[:3]))

    def move_line(self, pos, extra=0.0, axis=None, speed=0.02, j4=None):
        """Straight-line tool move at `speed` m/s (slowed down if a joint is too slow)."""
        d = self.ik_d
        for a, v in zip(self.qadr, self.target):
            d.qpos[a] = v
        mujoco.mj_kinematics(self.m, d)
        p0, _ = self.tool_point(d, extra)
        dist = np.linalg.norm(np.array(pos) - p0)
        n = max(1, int(dist / 0.002))
        q = self.target.copy()
        for i in range(1, n + 1):
            pi = p0 + (np.array(pos) - p0) * i / n
            q, err = self.ik(pi, q, extra, axis)
            if j4 is not None:
                q[3] = j4
            dt = max((dist / n) / speed, float(np.max(np.abs(q - self.target) / SPEED)))
            start = self.target.copy()
            steps = max(1, int(dt / self.m.opt.timestep))
            for k in range(1, steps + 1, 5):
                self.target = start + (q - start) * min(1, k / steps)
                self.step(5)
            self.target = q
        return err


# ==================================================================== demos
def demo_range(arm):
    print("[range] each joint through its full mechanical range")
    home = np.array([0, 0.3, 1.6, 0])
    arm.move_joints(home)
    for i, j in enumerate(ARM):
        for v in (arm.lo[i], arm.hi[i], home[i]):
            q = home.copy(); q[i] = v
            if i == 0:
                q[1], q[2] = 0.0, 0.4          # arm up, so it passes over the pen cup
            if i == 1:
                q[2] = 0.0                      # stretch the arm for the shoulder sweep
            if i == 2:
                q[1] = -0.6 if v >= 0 else 0.6  # lean away from the fold so the gripper clears the desk and base
            arm.move_joints(q, settle=0.1)
            print(f"  {j}: target {math.degrees(v):7.1f} deg, reached {math.degrees(arm.q()[i]):7.1f} deg")
    arm.move_joints(home)


def demo_pen(arm):
    print("[pen] take the pen from the cup and hand it over")
    cup = arm.d.body("cup").xpos.copy()
    yaw = math.atan2(cup[1], cup[0])
    side = np.array([math.cos(yaw), math.sin(yaw), 0])
    arm.gripper(GRIP_OPEN, 0.3)
    grasp = cup + np.array([0, 0, 0.075])
    pre = grasp - side * 0.035
    q, _ = arm.ik(pre + [0, 0, 0.03], np.array([yaw, 0.3, 1.3, 0]))
    arm.move_joints(q)
    arm.move_line(pre)
    arm.move_line(grasp, speed=0.01)
    arm.gripper(GRIP_CLOSED, 1.0)
    arm.move_line(grasp + [0, 0, 0.05], speed=0.01)
    pen_z = arm.d.body("pen").xpos[2]
    print(f"  pen lifted to z = {pen_z * 1000:.0f} mm ({'OK' if pen_z > 0.10 else 'SLIPPED'})")
    give = np.array([0.02, -0.15, 0.12])
    qg = arm.target.copy(); qg[0] = math.atan2(give[1], give[0])
    arm.move_joints(qg)
    arm.move_line(give, speed=0.015)
    print("  pen held out to Michał, opening the gripper")
    arm.gripper(GRIP_OPEN, 1.0)
    arm.move_joints(np.array([0, 0.3, 1.6, 0]))


def heart(n=140, size=0.016):
    t = np.linspace(0, 2 * math.pi, n)
    x = 16 * np.sin(t) ** 3
    y = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
    return np.c_[y, x] / 17 * size           # heart pointing towards the robot base


def demo_heart(arm):
    print("[heart] draw a heart with the marker")
    # The marker is held ACROSS the fingers (along the J4 axis), so it points down
    # when the forearm is roughly horizontal - like holding a pen in a fist.
    centre = np.array([0.165, -0.01, 0.0])
    TIP = np.array([0.042, 0.0, 0.0])          # marker tip in the tool frame
    q, _ = arm.ik(centre + [0, 0, 0.03], np.array([0, 0.8, 1.4, 0]), extra=TIP)
    arm.set_q(q)
    arm.grip = GRIP_OPEN
    p, R = arm.tool_point(arm.d)
    yax = -R[:, 0]; xax = R[:, 1]; zax = np.cross(xax, yax)
    quat = np.zeros(4); mujoco.mju_mat2Quat(quat, np.c_[xax, yax, zax].flatten())
    adr = arm.m.joint("marker").qposadr[0]
    arm.d.qpos[adr:adr + 3] = p
    arm.d.qpos[adr + 3:adr + 7] = quat
    for f in ("finger_l_joint", "finger_r_joint"):   # fingers already around the marker
        arm.d.qpos[arm.m.joint(f).qposadr[0]] = 0.0038
    arm.grip = GRIP_CLOSED
    arm.d.qvel[:] = 0
    mujoco.mj_forward(arm.m, arm.d)
    arm.step(400)
    arm.extra_tip = 1.0
    pts = heart()
    lift = 0.012
    first = centre + [pts[0, 0], pts[0, 1], 0.001]
    arm.move_line(first + [0, 0, lift], extra=TIP, speed=0.02)
    arm.move_line(first, extra=TIP, speed=0.008)
    worst = 0
    for p2 in pts[1:]:
        e = arm.move_line(centre + [p2[0], p2[1], 0.001], extra=TIP, speed=0.012)
        worst = max(worst, e)
    arm.move_line(centre + [pts[-1, 0], pts[-1, 1], lift], extra=TIP, speed=0.01)
    tr = np.array(arm.trace)
    print(f"  drawn points: {len(tr)}, IK error max {worst * 1000:.2f} mm")
    if len(tr):
        ref = centre[:2] + pts
        dev = [np.min(np.linalg.norm(ref - t[:2], axis=1)) for t in tr]
        print(f"  line deviation from the ideal heart: mean {np.mean(dev)*1000:.2f} mm, max {np.max(dev)*1000:.2f} mm")
    np.save(os.path.join(HERE, "heart_trace.npy"), tr)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", default="all", choices=["pen", "heart", "range", "all"])
    ap.add_argument("--headless", action="store_true")
    a = ap.parse_args()
    demos = {"range": demo_range, "pen": demo_pen, "heart": demo_heart}
    names = ["range", "pen", "heart"] if a.demo == "all" else [a.demo]
    if a.headless:
        for nm in names:
            arm = Arm(); arm.set_q([0, 0.3, 1.6, 0]); demos[nm](arm)
            print("  max joint lag behind target (deg):", np.round(np.degrees(arm.max_lag), 2))
    else:
        import mujoco.viewer
        for nm in names:
            arm = Arm()
            with mujoco.viewer.launch_passive(arm.m, arm.d) as v:
                arm.viewer = v
                arm.set_q([0, 0.3, 1.6, 0]); v.sync()
                demos[nm](arm)
                print("  max joint lag behind target (deg):", np.round(np.degrees(arm.max_lag), 2))
                print("  close the window to continue")
                while v.is_running():
                    v.sync(); time.sleep(0.02)
