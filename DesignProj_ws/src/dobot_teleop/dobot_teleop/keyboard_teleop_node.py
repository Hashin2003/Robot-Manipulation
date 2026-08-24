import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from dobot_teleop.keyboard import Keyboard

class KeyboardTeleopNode(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_node')

        self.keyboard = Keyboard()
        self.keyboard_enabled = False
        self.mode = 'joint'

        #track the current movement so duplicate press events do not spam commands
        self.current_cmd = None

        self.command_pub = self.create_publisher(String, '/dobot_teleop/command', 10 )

        self.create_timer(0.01, self.keyboard_callback)

        self.get_logger().info('Keyboard teleop ready.')
        self.get_logger().info( 'Keypad * — enable/disable | ESC — stop | '  'M — toggle mode | H — home | E — suction | F5 — auto stack')

    def normalise_key_code(self, key_code):
        if isinstance(key_code, list):
            return key_code[0]
        return key_code

    def keyboard_callback(self):
        key = self.keyboard.read_key()

        if key == (None, None):
            return

        key_code, key_state = key
        key_code = self.normalise_key_code(key_code)

        # enable/disable keyoard control
        if (key_state == 1 and  key_code in ['KEY_KPASTERISK', 'KEY_NUMERIC_STAR', 'KEY_8'] ):
            self.keyboard_enabled = not self.keyboard_enabled
            self.get_logger().info( f'Keyboard: {"ON" if self.keyboard_enabled else "OFF"}')

            if not self.keyboard_enabled:
                self.current_cmd = None
                self.publish_command('stop')
            return

        # Emergency stop
        if key_code == 'KEY_ESC' and key_state == 1:
            self.get_logger().warn('EMERGENCY STOP')
            self.current_cmd = None
            self.publish_command('stop')
            self.keyboard_enabled = False
            return

        # ignore all other keys when disabled
        if not self.keyboard_enabled:
            return

        # other functions
        if key_state == 1:
            if key_code == 'KEY_M':
                self.mode = 'cartesian' if self.mode == 'joint' else 'joint'
                self.current_cmd = None
                self.publish_command('stop')
                self.get_logger().info(f'Mode: {self.mode.upper()}')
                return

            if key_code == 'KEY_E':
                self.publish_command('toggle_suction')
                return

            if key_code == 'KEY_H':
                self.current_cmd = None
                self.publish_command('home')
                return

            if key_code == 'KEY_F5':
                self.current_cmd = None
                self.get_logger().info('Starting stacking.')
                self.publish_command('stack')
                return

        # movement keys
        cmd = self.convert_key(key_code, key_state)

        if cmd is None:
            return

        if key_state == 1:              #send command once and hold motion until real release event
            if cmd != self.current_cmd:
                self.current_cmd = cmd
                self.publish_command(cmd, log=False)
            return

        #only release the matching active command
        if key_state == 0:
            release_cmd = cmd
            press_cmd = release_cmd.replace(':release', ':press')

            if self.current_cmd == press_cmd:
                self.current_cmd = None
                self.publish_command(release_cmd, log=False)
            return

    def convert_key(self, key_code, key_state):
        action = 'press' if key_state == 1 else 'release'

        joint_map = {
            'KEY_LEFT':  'joint1_negative',
            'KEY_RIGHT': 'joint1_positive',
            'KEY_UP':    'joint2_positive',
            'KEY_DOWN':  'joint2_negative',
            'KEY_W':     'joint3_positive',
            'KEY_S':     'joint3_negative',
            'KEY_A':     'joint4_negative',
            'KEY_D':     'joint4_positive',
        }

        cart_map = {
            'KEY_LEFT':  'y_negative',
            'KEY_RIGHT': 'y_positive',
            'KEY_UP':    'x_positive',
            'KEY_DOWN':  'x_negative',
            'KEY_W':     'z_positive',
            'KEY_S':     'z_negative',
            'KEY_A':     'r_negative',
            'KEY_D':     'r_positive',
        }

        key_map = joint_map if self.mode == 'joint' else cart_map

        if key_code not in key_map:
            return None

        return f'{self.mode}:{key_map[key_code]}:{action}'

    def publish_command(self, command, log=True):
        msg = String()
        msg.data = command
        self.command_pub.publish(msg)

        if log:
            self.get_logger().info(f'Published: {command}')

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
