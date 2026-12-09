import numpy as np
import pandas as pd
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import Twist, PoseStamped 
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

theta_cst = 0.5
GAMMA = 0.001

p_gain = 0.7
J = np.array([[0, 0], [0, 0], [p_gain, 0], [0, p_gain]])
# 0.35
k = np.array([0.35, 0.01, 0.015, 0.01])
prev_a_hat = np.zeros(4)

# Critically damped P matrix (zeta ~ 1.04 for optimal, overshoot-free error convergence)
d_gain = 1 # sqrt(3) good : 1
P = np.array([
    [d_gain, 0, 1, 0],
    [0, d_gain, 0, 1],
    [1, 0, d_gain, 0],
    [0, 1, 0, d_gain]
    ])
    
dT = 0.1

def compute_v(dF):
    return float(np.linalg.norm(dF))

def compute_theta(dF):
    dF_flat = dF.ravel()
    return math.atan2(dF_flat[1], dF_flat[0])

def compute_B(dF, theta=None):
    theta_ = theta if theta is not None else compute_theta(dF)
    # Antigravity
    v_ = max(compute_v(dF), 0.01)
    # Nous : pb si norm(dF) = 0, le controlleur ne commande plus au robot d'avancer(je ne sais mathématiquement pa pourquoi)
    # v_ = compute_v(dF)
    return np.array([[math.cos(theta_), -v_ * math.sin(theta_)], [math.sin(theta_), v_ * math.cos(theta_)]])

def compute_error(F, dF, F_d, dF_d):
    return np.vstack([F - F_d, dF - dF_d])

def compute_w(F, dF, F_d, dF_d):
    err_ = compute_error(F, dF, F_d, dF_d)
    return 2 * J.T @ P @ err_

def compute_a_hat(i, gamma, norm_w):
    a_hat_dot = GAMMA * (gamma[i]*gamma[i] * norm_w*norm_w + theta_cst*gamma[i]*norm_w) / (gamma[i]*norm_w + theta_cst) - GAMMA * k[i] * prev_a_hat[i]
    val = prev_a_hat[i] + dT * a_hat_dot
    return val
    # Antigravity
    # return float(np.clip(val, 0.0, 1.5))

def compute_gamma(F, dF, F_d, dF_d, ddF_d):
    err_ = compute_error(F, dF, F_d, dF_d)
    norm_err_ = np.linalg.norm(err_)
    norm_v_ = np.linalg.norm(dF)
    norm_ddF_d_ = np.linalg.norm(ddF_d)
    return np.array([1, norm_err_, norm_v_, norm_ddF_d_])


def compute_k0(F, dF, F_d, dF_d, ddF_d):
    result = 0.0
    
    gamma_ = compute_gamma(F, dF, F_d, dF_d, ddF_d)
    w_ = compute_w(F, dF, F_d, dF_d)
    norm_w_ = np.linalg.norm(w_)

    for i in range(4):
        a_hat_ = compute_a_hat(i, gamma_, norm_w_)
        a_hat_ = max(0.0, a_hat_)
        denom = gamma_[i]*norm_w_ + theta_cst
        if abs(denom) > 1e-6:
            result += (a_hat_*gamma_[i]*gamma_[i] * norm_w_ + theta_cst*gamma_[i]*a_hat_) / denom
        prev_a_hat[i] = a_hat_

    return result

# Antigravity version
# def compute_mu(F, dF, F_d, dF_d, ddF_d):
#     k0_ = compute_k0(F, dF, F_d, dF_d, ddF_d)
#     w_ = compute_w(F, dF, F_d, dF_d)
#     norm_w_ = np.linalg.norm(w_)
#     EPSILON = 0.65  # Boundary layer: smooth linear proportional scaling; eliminates bang-bang saturation
#     return - k0_ * (w_ / (norm_w_ + EPSILON))

def compute_mu(F, dF, F_d, dF_d, ddF_d):
    k0_ = compute_k0(F, dF, F_d, dF_d, ddF_d)
    w_ = compute_w(F, dF, F_d, dF_d)
    norm_w_ = np.linalg.norm(w_)
    if norm_w_ < 1e-6:
        return np.zeros_like(w_)
    return - k0_ * (w_ / norm_w_)

def compute_nu(F, dF, F_d, dF_d, ddF_d, theta=None):
    B_ = compute_B(dF, theta)
    mu_ = compute_mu(F, dF, F_d, dF_d, ddF_d)
    return np.linalg.inv(B_) @ mu_

def compute_Un(F, dF, F_d, dF_d, ddF_d, theta=None):
    B_ = compute_B(dF, theta)
    err_ = compute_error(F, dF, F_d, dF_d)
    return np.linalg.inv(B_) @ (ddF_d - J.T @ P @ err_)



def command_output(F, dF, F_d, dF_d, ddF_d, theta=None):
    U = compute_Un(F, dF, F_d, dF_d, ddF_d, theta) + compute_nu(F, dF, F_d, dF_d, ddF_d, theta)
    return U

# _ddF = np.array([[1], [0]])
# _dF = dT * _ddF
# _F = dT * _dF

# print(_ddF.shape)
# print(_dF.shape)
# print(_F.shape)

# print(_ddF_d.shape)
# print(_dF_d.shape)
# print(_F_d.shape)

# cmd = command_output(_F, _dF, _F_d, _dF_d, _ddF_d)
# V_lin = cmd[0] 
# V_angular = cmd[1]
# print("Linear velocity :", cmd[0], "| Angular velocity :",cmd[1])

# R = 0.33
# L = 1.0

# Vleft = V_lin/R - V_angular*L/2*R
# Vright = Vleft + V_angular*L/R
# print("Left wheel :", Vleft, "| Right wheel :", Vright)

# R = radius of wheel
# L = base length wheels

save_traj = []
save_input = []
save_output = []

save_state = []
save_t = []

class ControlerNode(Node):
    def __init__(self):
        super().__init__("controler_node")
        global prev_a_hat
        prev_a_hat = np.zeros(4)
        self.declare_parameter("odom_topic", "/odometry/filtered")
        odom_topic = self.get_parameter("odom_topic").value

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub_odom = self.create_subscription(Odometry, odom_topic, self.callback_odom, 10)
        self.sub_imu = self.create_subscription(Imu, "/imu", self.callback_imu, 10)
        self.timer = self.create_timer(dT, self.callback)
        self.t = 0.0

        self.dx = 0.0 
        self.dy = 0.0
        self.x = 0.0
        self.y = 0.0

        self.theta = 0.0
        self.v_cmd = 0.0
        self.prev_w_ang = 0.0
        self.linear_acc_x = 0.0
        self.linear_acc_y = 0.0

        self.odom_received = False
        self.get_logger().info(f"Subscribed to odometry on: {odom_topic}")

        # Path publishers for RViz visualization
        self.pub_path = self.create_publisher(Path, "/rf2o_path", 10)
        self.pub_filtered_path = self.create_publisher(Path, "/filtered_path", 10)
        self.path_msg = Path()
        self.path_msg.header.frame_id = "odom"

        # Desired reference trajectory path publisher
        self.pub_desired_path = self.create_publisher(Path, "/desired_path", 10)
        self.desired_path_msg = Path()
        self.desired_path_msg.header.frame_id = "odom"

    def callback_odom(self, msg):
        self.x = msg.pose.pose.position.x + 0.75
        self.y = msg.pose.pose.position.y

        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        
        norm_q = qx*qx + qy*qy + qz*qz + qw*qw
        if norm_q > 1e-4:
            siny_cosp = 2.0 * (qw * qz + qx * qy)
            cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
            self.theta = math.atan2(siny_cosp, cosy_cosp)

        raw_vx = msg.twist.twist.linear.x

        self.dx = raw_vx * np.cos(self.theta)
        self.dy = raw_vx * np.sin(self.theta)
        self.odom_received = True

        # Append to path and publish for RViz
        pose_st = PoseStamped()
        pose_st.header.stamp = msg.header.stamp
        pose_st.header.frame_id = "odom"
        pose_st.pose = msg.pose.pose
        self.path_msg.poses.append(pose_st)
        if len(self.path_msg.poses) > 2000:
            self.path_msg.poses.pop(0)
        self.pub_path.publish(self.path_msg)
        self.pub_filtered_path.publish(self.path_msg)

    def callback_imu(self, msg):
        # Body-frame linear acceleration
        ax_body = msg.linear_acceleration.x
        ay_body = msg.linear_acceleration.y

        # Rotate body-frame acceleration into world coordinates
        self.linear_acc_x = ax_body * math.cos(self.theta) - ay_body * math.sin(self.theta)
        self.linear_acc_y = ax_body * math.sin(self.theta) + ay_body * math.cos(self.theta)

    def callback(self):
        if not self.odom_received:
            return

        _F = np.array([[self.x], [self.y]])
        _dF = np.array([[self.dx], [self.dy]])

        save_state.append([_F, _dF])

        # V_DESIRED = 0.1  # m/s (within TurtleBot3 Burger limits)
        # _F_d = np.array([[V_DESIRED * self.t], [0.0]])
        # _dF_d = np.array([[V_DESIRED], [0.0]])
        # _ddF_d = np.array([[0.0], [0.0]])

        eight_shape_size = 3
        # Figure-8 reference trajectory (lemniscate) 3m x 3m for 4.5m x 4.5m arena
        Ax, Ay = eight_shape_size/2, -eight_shape_size/2
        wx, wy = 0.04, 0.08
        speed_factor = 1.0
        _F_d = np.array([[Ax * math.sin(speed_factor * wx * self.t)], [Ay * math.sin(speed_factor * wy * self.t)]])
        _dF_d = np.array([[Ax * wx * math.cos(wx * self.t)], [Ay * wy * math.cos(wy * self.t)]])
        _ddF_d = np.array([[-Ax * (wx**2) * math.sin(wx * self.t)], [-Ay * (wy**2) * math.sin(wy * self.t)]])
	
        # SAVET
        save_traj.append([_F_d, _dF_d, _ddF_d])

        self.t += dT
        
        # SAVER
        save_t.append(self.t)

        # Publish desired reference path for RViz
        des_pose = PoseStamped()
        des_pose.header.stamp = self.get_clock().now().to_msg()
        des_pose.header.frame_id = "odom"
        des_pose.pose.position.x = float(_F_d[0, 0])
        des_pose.pose.position.y = float(_F_d[1, 0])
        self.desired_path_msg.poses.append(des_pose)
        if len(self.desired_path_msg.poses) > 2000:
            self.desired_path_msg.poses.pop(0)
        self.pub_desired_path.publish(self.desired_path_msg)

        cmd = command_output(_F, _dF, _F_d, _dF_d, _ddF_d, self.theta)
        
        # SAVER
        save_output.append([cmd[0], cmd[1]])

        a_lin = float(cmd[0, 0]) if hasattr(cmd[0], '__len__') else float(cmd[0])
        w_ang = float(cmd[1, 0]) if hasattr(cmd[1], '__len__') else float(cmd[1])

        # Guard against NaN / Inf
        if math.isnan(a_lin) or math.isinf(a_lin):
            a_lin = 0.0
        if math.isnan(w_ang) or math.isinf(w_ang):
            w_ang = 0.0

        # Integrate acceleration into velocity
        self.v_cmd += a_lin * dT

        # TurtleBot3 Burger limits
        MAX_LIN_VEL = 0.22   # m/s
        MIN_LIN_VEL = 0.0    # Forward-only motion along trajectory; prevents reverse wheel spinning
        MAX_ANG_VEL = 0.4   # rad/s: guarantees delta-theta <= 7.4 deg per 200ms scan for RF2O convergence

        # Slew-rate limiting on angular acceleration (tuned for smooth response without steering lag)
        MAX_ANG_ACCEL = 2.5  # rad/s^2
        dw_max = MAX_ANG_ACCEL * dT
        w_ang = float(np.clip(w_ang, self.prev_w_ang - dw_max, self.prev_w_ang + dw_max))
        w_ang = float(np.clip(w_ang, -MAX_ANG_VEL, MAX_ANG_VEL))
        self.prev_w_ang = w_ang

        v_lin = float(np.clip(self.v_cmd, MIN_LIN_VEL, MAX_LIN_VEL))
        self.v_cmd = v_lin
        
        err_dist = math.hypot(self.x - _F_d[0, 0], self.y - _F_d[1, 0])
        print(f"Pose: ({self.x:+.2f}, {self.y:+.2f}) | Des: ({_F_d[0,0]:+.2f}, {_F_d[1,0]:+.2f}) | Err: {err_dist:.3f}m | Lin: {v_lin:+.2f} m/s | Ang: {w_ang:+.2f} rad/s | Yaw: 			{math.degrees(self.theta):+.1f}°", flush=True)

        # SAVER
        save_input.append([v_lin, w_ang])

        cmd_msg = Twist()
        #cmd_msg.header.stamp = self.get_clock().now().to_msg()
        #cmd_msg.header.frame_id = 'base_link'
        cmd_msg.linear.x = v_lin
        cmd_msg.angular.z = w_ang

		if (self.t > 160.0)
			cmd_msg.linear.x = 0.0
        	cmd_msg.angular.z = 0.0
        self.pub_cmd.publish(cmd_msg)

def save_data_to_csv(filename="simulation_data.csv"):
    if not save_t:
        print("No data recorded, skipping CSV export.")
        return

    rows = []
    # zip() safely stops at the shortest list in case Ctrl+C hit mid-callback
    for t, state, traj, out, inp in zip(save_t, save_state, save_traj, save_output, save_input):
        _F, _dF = state
        _F_d, _dF_d, _ddF_d = traj
        cmd_0, cmd_1 = out
        v_lin, w_ang = inp

        rows.append([
            float(t),
            float(_F[0, 0]), float(_F[1, 0]),
            float(_dF[0, 0]), float(_dF[1, 0]),
            float(_F_d[0, 0]), float(_F_d[1, 0]),
            float(_dF_d[0, 0]), float(_dF_d[1, 0]),
            float(_ddF_d[0, 0]), float(_ddF_d[1, 0]),
            float(np.squeeze(cmd_0)), float(np.squeeze(cmd_1)),
            float(v_lin), float(w_ang),
        ])

    columns = [
        "t",
        "x", "y",
        "dx", "dy",
        "x_d", "y_d",
        "dx_d", "dy_d",
        "ddx_d", "ddy_d",
        "cmd_a_lin", "cmd_w_ang",
        "v_lin", "w_ang",
    ]

    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(filename, index=False)
    print(f"Saved {len(rows)} rows to {filename}")

def main(args=None):
    rclpy.init(args=args)
    node = ControlerNode()

    print("Node on")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            stop_msg = Twist()
            stop_msg.twist.linear.x = 0.0
            stop_msg.twist.angular.z = 0.0
            node.pub_cmd.publish(stop_msg)
        except Exception:
            pass
            
        # 2. Save the recorded data to CSV
        save_data_to_csv("simulation_data.csv")
        
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
