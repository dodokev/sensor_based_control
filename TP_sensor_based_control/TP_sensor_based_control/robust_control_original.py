import numpy as np
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

theta_cst = 0.5
GAMMA = 0.01

J = np.array([[0, 0], [0, 0], [1, 0], [0, 1]])
k = np.array([0.35, 0.01, 0.015, 0.01])
prev_a_hat = np.zeros(4)

P = np.array([
    [math.sqrt(3), 0, 1, 0],
    [0, math.sqrt(3), 0, 1],
    [1, 0, math.sqrt(3), 0],
    [0, 1, 0, math.sqrt(3)]
    ])
    
dT = 0.1

def compute_v(dF):
    return float(np.linalg.norm(dF))

def compute_theta(dF):
    dF_flat = dF.ravel()
    return math.atan2(dF_flat[1], dF_flat[0])

def compute_B(dF, theta=None):
    theta_ = theta if theta is not None else compute_theta(dF)
    v_ = max(compute_v(dF), 0.05)
    return np.array([[math.cos(theta_), -v_ * math.sin(theta_)], [math.sin(theta_), v_ * math.cos(theta_)]])

def compute_error(F, dF, F_d, dF_d):
    return np.vstack([F - F_d, dF - dF_d])

def compute_w(F, dF, F_d, dF_d):
    err_ = compute_error(F, dF, F_d, dF_d)
    return 2 * J.T @ P @ err_

def compute_a_hat(i, gamma, norm_w):
    a_hat_dot = GAMMA * (gamma[i]*gamma[i] * norm_w*norm_w + theta_cst*gamma[i]*norm_w) / (gamma[i]*norm_w + theta_cst) - GAMMA * k[i] * prev_a_hat[i]
    return prev_a_hat[i] + dT * a_hat_dot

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



class ControlerNode(Node):
    def __init__(self):
        super().__init__("controler_node")
        global prev_a_hat
        prev_a_hat = np.zeros(4)
        self.pub_cmd = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        self.declare_parameter("odom_topic", "/odometry/filtered")
        odom_topic = self.get_parameter("odom_topic").get_parameter_value().string_value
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
        self.linear_acc_x = 0.0
        self.linear_acc_y = 0.0

        # RViz Path publishers
        self.pub_filtered_path = self.create_publisher(Path, "/filtered_path", 10)
        self.filtered_path_msg = Path()
        self.filtered_path_msg.header.frame_id = "odom"

        self.pub_desired_path = self.create_publisher(Path, "/desired_path", 10)
        self.desired_path_msg = Path()
        self.desired_path_msg.header.frame_id = "odom"

    def callback_odom(self, msg):
        self.x = msg.pose.pose.position.x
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

        v_lin = msg.twist.twist.linear.x
        self.dx = v_lin * math.cos(self.theta)
        self.dy = v_lin * math.sin(self.theta)

        # Publish filtered path for RViz
        pose_st = PoseStamped()
        pose_st.header.stamp = msg.header.stamp
        pose_st.header.frame_id = "odom"
        pose_st.pose = msg.pose.pose
        self.filtered_path_msg.poses.append(pose_st)
        if len(self.filtered_path_msg.poses) > 2000:
            self.filtered_path_msg.poses.pop(0)
        self.pub_filtered_path.publish(self.filtered_path_msg)

    def callback_imu(self, msg):
        # Body-frame linear acceleration
        ax_body = msg.linear_acceleration.x
        ay_body = msg.linear_acceleration.y

        # Rotate body-frame acceleration into world coordinates
        self.linear_acc_x = ax_body * math.cos(self.theta) - ay_body * math.sin(self.theta)
        self.linear_acc_y = ax_body * math.sin(self.theta) + ay_body * math.cos(self.theta)

    def callback(self):
        _F = np.array([[self.x], [self.y]])
        _dF = np.array([[self.dx], [self.dy]])

        Ax, Ay = 1.5, -1.5 # Trajectory size: 3m x 3m (Ax=1.5 => span -1.5 to +1.5)
        wx, wy = 0.04, 0.08
        _F_d = np.array([[Ax * math.sin(wx * self.t)], [Ay * math.sin(wy * self.t)]])
        _dF_d = np.array([[Ax * wx * math.cos(wx * self.t)], [Ay * wy * math.cos(wy * self.t)]])
        _ddF_d = np.array([[-Ax * (wx**2) * math.sin(wx * self.t)], [-Ay * (wy**2) * math.sin(wy * self.t)]])

        self.t += dT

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
        MAX_ANG_VEL = 2.84   # rad/s
        v_lin = float(np.clip(self.v_cmd, -MAX_LIN_VEL, MAX_LIN_VEL))
        self.v_cmd = v_lin
        w_ang = float(np.clip(w_ang, -MAX_ANG_VEL, MAX_ANG_VEL))

        err_dist = math.hypot(self.x - _F_d[0, 0], self.y - _F_d[1, 0])
        print(f"Pose: ({self.x:+.2f}, {self.y:+.2f}) | Des: ({_F_d[0,0]:+.2f}, {_F_d[1,0]:+.2f}) | Err: {err_dist:.3f}m | Lin: {v_lin:+.2f} m/s | Ang: {w_ang:+.2f} rad/s | Yaw: {math.degrees(self.theta):+.1f}°", flush=True)

        cmd_msg = TwistStamped()
        cmd_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_msg.header.frame_id = 'base_link'
        cmd_msg.twist.linear.x = v_lin
        cmd_msg.twist.angular.z = w_ang

        self.pub_cmd.publish(cmd_msg)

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
            stop_msg = TwistStamped()
            stop_msg.header.stamp = node.get_clock().now().to_msg()
            stop_msg.header.frame_id = 'base_link'
            stop_msg.twist.linear.x = 0.0
            stop_msg.twist.angular.z = 0.0
            node.pub_cmd.publish(stop_msg)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()