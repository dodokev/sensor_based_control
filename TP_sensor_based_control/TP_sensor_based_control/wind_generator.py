import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

import random
import subprocess


class WindGeneratorNode(Node):
    def __init__(self):
        super().__init__('wind_generator_node')
        # Parameter declarations
        self.declare_parameter('gust_duration', 0.5)        # Fixed 1.0s gust duration
        self.declare_parameter('min_calm_time', 50.0)        # Min seconds between gusts
        self.declare_parameter('max_calm_time', 59.0)        # Max seconds between gusts
        self.declare_parameter('min_gust_force', 3.0)       # Min lateral force in Newtons
        self.declare_parameter('max_gust_force', 5.0)       # Max lateral force in Newtons
        self.declare_parameter('model_name', 'burger')      # Target model

        self.gust_duration = float(self.get_parameter('gust_duration').value)
        self.min_calm = float(self.get_parameter('min_calm_time').value)
        self.max_calm = float(self.get_parameter('max_calm_time').value)
        self.min_force = float(self.get_parameter('min_gust_force').value)
        self.max_force = float(self.get_parameter('max_gust_force').value)
        self.model_name = str(self.get_parameter('model_name').value)

        # State: 'CALM' or 'GUST'
        self.state = 'CALM'
        self.timer_period = 0.1  # 10 Hz resolution
        self.state_time_remaining = random.uniform(2.0, self.max_calm) # initial wait

        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.get_logger().info(
            f'Random Wind Generator Active: 1.0s gusts of {self.min_force:.1f}N-{self.max_force:.1f}N pushing left (+Y) every {self.min_calm:.1f}s-{self.max_calm:.1f}s.'
        )

    def timer_callback(self):
        self.state_time_remaining -= self.timer_period

        if self.state == 'CALM':
            if self.state_time_remaining <= 0.0:
                # Transition to GUST
                self.state = 'GUST'
                self.state_time_remaining = self.gust_duration
                fy = random.uniform(self.min_force, self.max_force)
                self.apply_force(fy)
                self.get_logger().info(
                    f'>>> [WIND GUST STARTED] Fy = +{fy:.2f} N pushing left for {self.gust_duration:.1f}s <<<'
                )

        elif self.state == 'GUST':
            if self.state_time_remaining <= 0.0:
                # Transition to CALM
                self.state = 'CALM'
                self.clear_wind()
                self.state_time_remaining = random.uniform(self.min_calm, self.max_calm)
                self.get_logger().info(
                    f'--- [WIND GUST ENDED] Calm for {self.state_time_remaining:.1f}s ---'
                )

    def apply_force(self, fy):
        payload = f"entity: {{name: '{self.model_name}', type: MODEL}}, wrench: {{force: {{x: 0.0, y: {fy:.2f}, z: 0.0}}}}"
        cmd = [
            'gz', 'topic',
            '-t', '/world/default/wrench/persistent',
            '-m', 'gz.msgs.EntityWrench',
            '-p', payload
        ]
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            self.get_logger().warn(f'Failed to apply wind wrench: {e}')

    def clear_wind(self):
        # 1. Overwrite persistent force to 0
        zero_payload = f"entity: {{name: '{self.model_name}', type: MODEL}}, wrench: {{force: {{x: 0.0, y: 0.0, z: 0.0}}}}"
        cmd_zero = [
            'gz', 'topic',
            '-t', '/world/default/wrench/persistent',
            '-m', 'gz.msgs.EntityWrench',
            '-p', zero_payload
        ]
        # 2. Clear wrench entry
        clear_payload = f"name: '{self.model_name}', type: MODEL"
        cmd_clear = [
            'gz', 'topic',
            '-t', '/world/default/wrench/clear',
            '-m', 'gz.msgs.Entity',
            '-p', clear_payload
        ]
        try:
            subprocess.Popen(cmd_zero, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.Popen(cmd_clear, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = WindGeneratorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.clear_wind()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
