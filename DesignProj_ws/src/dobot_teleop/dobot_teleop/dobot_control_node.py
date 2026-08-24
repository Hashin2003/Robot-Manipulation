import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
from sensor_msgs.msg import JointState

from dobot_interface.action import PosePTP
from dobot_teleop.dobot_client import DobotClient, LIMITS
from dobot_teleop.dobot_kinematics import forward_kinematics, inverse_kinematics

#Offset values
Block_W = 34.0
Block_H = 34.0

Move_timeout= 10.0

spacing = Block_W + 5.0

grid_CX = 92.0
grid_CY = -201.0

grid_Z = 32.5
grid_R = 0.0

wall_x0 = 135.0
wall_Y_start = 226.0
wall_z0 = 32.5
wall_R = 0.0

Approach_Offset = 50.0
Transit_Z = 100.0

#the high point the arm passes through between picking and placing
Home_POSE = (207.0, 0.0, 150.0, 0.0)

POSE_threshold = 0.5

# manual control constants
Joint_margin = 2.0

# cartesian step per timer tick(mm)- larger=faster movement
carte_move_STEP = 20.0
carte_R_STEP = 6.0

# cartesian timer refresh rate(s)
Carte_Timer_Period = 0.7

Manual_min_Z = 30.0

JOINT_MAP = {
    'joint1_positive': (0, LIMITS.J1MAX - Joint_margin),
    'joint1_negative': (0, LIMITS.J1MIN + Joint_margin),
    'joint2_positive': (1, LIMITS.J2MAX - Joint_margin),
    'joint2_negative': (1, LIMITS.J2MIN + Joint_margin),
    'joint3_positive': (2, LIMITS.J3MAX - Joint_margin),
    'joint3_negative': (2, LIMITS.J3MIN + Joint_margin),
    'joint4_positive': (3, LIMITS.J4MAX - Joint_margin),
    'joint4_negative': (3, LIMITS.J4MIN + Joint_margin),    }

CART_MAP = {    
    'x_positive': ('x',  1.0),
    'x_negative': ('x', -1.0),
    'y_positive': ('y',  1.0),
    'y_negative': ('y', -1.0),
    'z_positive': ('z',  1.0),
    'z_negative': ('z', -1.0),
    'r_positive': ('r',  1.0),
    'r_negative': ('r', -1.0),  }


class DobotControlNode(Node):

    def __init__(self):
        super().__init__('dobot_control_node')

        self.get_logger().info('Connecting to Dobot...')
        self.dobot = DobotClient()
        self.get_logger().info('Connected.')

        self.dobot_lock  = threading.RLock()
        self.busy        = False
        self.active_cmd  = None
        self.suction_on  = False

        # cartesian direction for hold to move
        self.cartesian_action = None

        self.create_subscription(String, '/dobot_teleop/command', self.command_callback, 10, callback_group=ReentrantCallbackGroup())

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.create_timer(0.1, self.publish_joint_states, callback_group=ReentrantCallbackGroup())

        #Cartesian refresh timer — resends goal while key held
        self.cartesian_timer = self.create_timer(Carte_Timer_Period, self.cartesian_timer_callback, callback_group=ReentrantCallbackGroup())

        self.goal_handle = None
        self.action_server = ActionServer(self, PosePTP, 'set_cartesian_ptp',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),)

        self.get_logger().info('Dobot control node ready.')

    # wrappers
    def safe_get_joint_state(self):
        with self.dobot_lock:
            return self.dobot.get_joint_state()

    def safe_set_joint_ptp(self, j1, j2, j3, j4):
        with self.dobot_lock:
            self.dobot.set_joint_ptp(j1, j2, j3, j4)

    def safe_stop(self):
        with self.dobot_lock:
            self.dobot.stop_current_action()

    def safe_set_suction(self, enabled):
        with self.dobot_lock:
            self.dobot.set_suction_cup(enabled)

    def safe_is_goal_valid(self, j1, j2, j3, j4):
        with self.dobot_lock:
            return self.dobot.is_goal_valid(j1, j2, j3, j4)

    def safe_start_homing(self):
        with self.dobot_lock:
            self.dobot.start_homing()

    # joint state publisher
    def publish_joint_states(self):
        try:
            joints = self.safe_get_joint_state()
        except Exception:
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4']
        msg.position = [math.radians(j) for j in joints]
        self.joint_pub.publish(msg)

    def command_callback(self, msg):
        cmd = msg.data

        if cmd == 'stop':
            self.active_cmd = None
            self.cartesian_action = None
            self.busy = False
            self.safe_stop()
            return

        elif cmd == 'toggle_suction':
            if self.busy:
                self.get_logger().warn('Ignoring suction toggle while stacking')
                return
            self.suction_on = not self.suction_on
            self.safe_set_suction(self.suction_on)
            self.get_logger().info(f'Suction: {"ON" if self.suction_on else "OFF"}')
            return

        elif cmd == 'home':
            if self.busy:
                self.get_logger().warn('Ignoring home while stacking')
                return
            self.active_cmd = None
            self.cartesian_action = None
            self.safe_stop()
            self.safe_start_homing()
            return

        elif cmd == 'suction_on':
            self.suction_on = True
            self.safe_set_suction(True)
            return

        elif cmd == 'suction_off':
            self.suction_on = False
            self.safe_set_suction(False)
            return

        elif cmd == 'stack':
            if self.busy:
                self.get_logger().warn('Already stacking')
                return
            self.active_cmd = None
            self.cartesian_action = None
            threading.Thread(target=self.run_stacking, daemon=True).start()
            return

        elif cmd.startswith('joint:'):
            if self.busy:
                self.get_logger().warn('Ignoring manual motion while stacking')
                return
            self.handle_joint_motion(cmd)
            return

        elif cmd.startswith('cartesian:'):
            if self.busy:
                self.get_logger().warn('Ignoring manual motion while stacking')
                return
            self.handle_cartesian_motion(cmd)
            return

    def handle_joint_motion(self, cmd):
        _, movement, action = cmd.split(':')

        if action == 'release':
            self.active_cmd = None
            self.safe_stop()
            return

        if action == 'press':
            # suppress repeat if already moving this direction
            if self.active_cmd == movement:
                return
            self.active_cmd = movement
            self._send_joint_goal(movement)

    def _send_joint_goal(self, movement):
        if movement not in JOINT_MAP:
            return

        try:
            joints = list(self.safe_get_joint_state())
        except Exception:
            return

        idx, limit = JOINT_MAP[movement]
        joints[idx] = limit  ## sending all the way to limit for the smooth continuous

        if not self.safe_is_goal_valid(*joints):
            self.get_logger().warn(f'Joint goal invalid: {[round(j,1) for j in joints]}')
            return

        self.safe_set_joint_ptp(*joints)

    def handle_cartesian_motion(self, cmd):
        _, movement, action = cmd.split(':')

        if action == 'release':
            self.active_cmd = None
            self.cartesian_action = None
            self.safe_stop()
            return

        if action == 'press':
            self.active_cmd = movement
            self.cartesian_action = movement
            self._send_cartesian_step(movement)

    def cartesian_timer_callback(self):
        #Resend cartesian goal every Carte_Timer_Period while key held
        if self.cartesian_action is not None and not self.busy:
            self._send_cartesian_step(self.cartesian_action)

    def _send_cartesian_step(self, movement):
        if movement not in CART_MAP:
            return

        axis, direction = CART_MAP[movement]

        try:
            j1, j2, j3, j4 = self.safe_get_joint_state()
        except Exception:
            return

        x, y, z, r = forward_kinematics(j1, j2, j3, j4)

        step = carte_R_STEP if axis == 'r' else carte_move_STEP

        nx = x + direction * step if axis == 'x' else x
        ny = y + direction * step if axis == 'y' else y
        nz = z + direction * step if axis == 'z' else z
        nr = r + direction * step if axis == 'r' else r

        if nz < Manual_min_Z:
            self.get_logger().warn('Manual Z lower limit reached.')
            return

        try:
            joints = inverse_kinematics(nx, ny, nz, nr)
        except ValueError:
            self.get_logger().warn( f'IK failed for ({nx:.1f},{ny:.1f},{nz:.1f},{nr:.1f})')
            return

        if not self.safe_is_goal_valid(*joints):
            self.get_logger().warn(f'Cartesian goal invalid ({nx:.1f},{ny:.1f},{nz:.1f},{nr:.1f})')
            return

        self.safe_set_joint_ptp(*joints)

    def move_to_pose(self, x, y, z, r):
        try:
            joints = inverse_kinematics(x, y, z, r)
        except ValueError:
            self.get_logger().error( f'IK failed for ({x:.1f},{y:.1f},{z:.1f},{r:.1f})')
            return False

        if not self.safe_is_goal_valid(*joints):
            self.get_logger().warn( f'Goal invalid ({x:.1f},{y:.1f},{z:.1f},{r:.1f})')
            return False

        self.safe_set_joint_ptp(*joints)

        deadline = time.time() + Move_timeout
        while time.time() < deadline:
            try:
                j1, j2, j3, j4 = self.safe_get_joint_state()
            except Exception as e:
                self.get_logger().warn(f'Could not read joint state: {e}')
                time.sleep(0.05)
                continue

            x_now, y_now, z_now, r_now = forward_kinematics(j1, j2, j3, j4)
            errors = [
                abs(x - x_now),
                abs(y - y_now),
                abs(z - z_now),
                abs(r - r_now),
            ]
            if all(e < POSE_threshold for e in errors):
                self.get_logger().info( f'WP | cart=({x:.1f},{y:.1f},{z:.1f},{r:.1f}) | '  f'joints=({j1:.2f},{j2:.2f},{j3:.2f},{j4:.2f})')
                return True

            time.sleep(0.05)

        self.get_logger().warn( f'Timeout moving to ({x:.1f},{y:.1f},{z:.1f},{r:.1f})'  f'; continuing anyway')
        return True

    def pick_and_place(self, px, py, pz, pr, lx, ly, lz, lr):
        pick_safe_z  = pz + Approach_Offset
        place_safe_z = lz + Approach_Offset
        transit_Z = max(Transit_Z, lz + Approach_Offset)

        # picking
        self.safe_set_suction(False)

        if not self.move_to_pose(px, py, pick_safe_z, pr):
            return False
        if not self.move_to_pose(px, py, pz + 5.0, pr):
            return False
        if not self.move_to_pose(px, py, pz, pr):
            return False

        self.safe_set_suction(True)
        time.sleep(0.5)

        # go up to transit height
        if not self.move_to_pose(px, py, Transit_Z, pr):
            return False

        # Swing through Home_POSE for maximum clearance
        if not self.move_to_pose(*Home_POSE):
            return False

        # placing 
        if not self.move_to_pose(lx, ly, Transit_Z, lr):
            return False
        if not self.move_to_pose(lx, ly, place_safe_z, lr):
            return False
        if not self.move_to_pose(lx, ly, lz + 5.0, lr):
            return False
        if not self.move_to_pose(lx, ly, lz, lr):
            return False

        self.safe_set_suction(False)
        time.sleep(0.3)

        if not self.move_to_pose(lx, ly, place_safe_z, lr):
            return False

        return True

    def run_stacking(self):
        self.busy = True

        try:
            grid = []
            for row in [-1, 0, 1]:
                for col in [-1, 0, 1]:
                    x = grid_CX + row * spacing
                    y = grid_CY + col * spacing
                    grid.append((x, y))

            wall = []
            for i in range(4):
                wall.append((
                    wall_x0 ,
                    wall_Y_start - i * spacing,
                    wall_z0 
                ))
            for i in range(3):
                wall.append((
                    wall_x0 ,
                    wall_Y_start - (i + 0.5) * spacing,
                    wall_z0  + Block_H
                ))
            for i in range(2):
                wall.append((
                    wall_x0 ,
                    wall_Y_start - (i + 1.0) * spacing,
                    wall_z0  + 2 * Block_H
                ))

            self.get_logger().info('Starting pyramid stacking...')

            for i in range(9):
                px, py = grid[i]
                lx, ly, lz = wall[i]

                self.get_logger().info( f'Block {i+1}/9: ' f'pick ({px:.1f},{py:.1f}) -> '  f'place ({lx:.1f},{ly:.1f}, z={lz:.1f})' )

                success = self.pick_and_place(
                    px, py, grid_Z, grid_R,
                    lx, ly, lz, wall_R)

                if not success:
                    self.get_logger().error(f'Failed on block {i+1}')
                    return

            self.get_logger().info('Stacking complete')

        finally:
            self.busy = False

    #action server callbacks
    def goal_callback(self, goal_request):
        pose = goal_request.pose_goal
        if len(pose) != 4:
            return GoalResponse.REJECT
        x, y, z, r = pose
        try:
            joints = inverse_kinematics(x, y, z, r)
        except ValueError:
            return GoalResponse.REJECT
        if not self.safe_is_goal_valid(*joints):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        if self.goal_handle is not None:
            if self.goal_handle.is_active:
                self.goal_handle.abort()
        self.goal_handle = goal_handle
        goal_handle.execute()

    def cancel_callback(self, goal_handle):
        self.safe_stop()
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        x_goal, y_goal, z_goal, r_goal = goal_handle.request.pose_goal

        try:
            joints = inverse_kinematics( x_goal, y_goal, z_goal, r_goal )
        except ValueError:
            goal_handle.abort()
            result = PosePTP.Result()
            result.success = False
            return result

        self.safe_set_joint_ptp(*joints)
        feedback = PosePTP.Feedback()

        while True:
            if goal_handle.is_cancel_requested:
                self.safe_stop()
                goal_handle.canceled()
                result = PosePTP.Result()
                result.success = False
                return result

            j1, j2, j3, j4 = self.safe_get_joint_state()
            x, y, z, r = forward_kinematics(j1, j2, j3, j4)

            feedback.pose_present = [ float(x), float(y), float(z), float(r) ]
            goal_handle.publish_feedback(feedback)

            errors = [
                abs(x_goal - x),
                abs(y_goal - y),
                abs(z_goal - z),
                abs(r_goal - r),
            ]

            if all(e < POSE_threshold for e in errors):
                break

            time.sleep(0.1)

        goal_handle.succeed()
        result = PosePTP.Result()
        result.success = True
        return result

def main(args=None):
    rclpy.init(args=args)
    node = DobotControlNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
