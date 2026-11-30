import math
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode   # service types: arm / change mode


class OffboardSquare(Node):
    def __init__(self):
        super().__init__('offboard_square')

        # ---- Parameters: settings you can change at launch without editing code
        self.declare_parameter('altitude', 2.5)    # metres above start, UP
        self.declare_parameter('side', 4.0)        # square side length, metres
        self.declare_parameter('tolerance', 0.3)   # "arrived" if closer than this (m)
        self.declare_parameter('hold_time', 2.0)   # seconds to pause at each corner
        alt = self.get_parameter('altitude').value
        side = self.get_parameter('side').value
        self.tol = self.get_parameter('tolerance').value
        self.hold = self.get_parameter('hold_time').value

        # ---- Waypoints in ENU: (x east, y north, z up), origin = takeoff spot
        self.waypoints = [
            (0.0,  0.0,  alt),   # straight up from start
            (side, 0.0,  alt),   # east
            (side, side, alt),   # north
            (0.0,  side, alt),   # west
            (0.0,  0.0,  alt),   # back to start
        ]
        self.idx = 0               # which waypoint we are currently flying to
        self.arrive_time = None    # when we first got close to this waypoint

        # ---- Remembered data
        self.state = State()
        self.pose = None
        self.phase = 'WAIT_FCU'    # current phase of the state machine
        self.warm = 0              # counter for the WARMUP phase
        self.last_req = self.get_clock().now()  # time of last mode/arm request
        self.land_sent = False

        # ---- ROS connections
        state_qos = QoSProfile(depth=10,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/mavros/state', self.on_state, state_qos)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self.on_pose, qos_profile_sensor_data)
        # Publisher: where we send our target position
        self.sp_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        # Service clients: used to ask MAVROS to arm / change mode
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        # The main loop runs 20 times per second (PX4 needs > 2 Hz)
        self.create_timer(0.05, self.loop)
        self.get_logger().info('offboard_square started')

    # ---------------- callbacks ----------------
    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        self.pose = msg.pose.position

    def log_result(self, label):
        """Returns a function that prints whether a service call succeeded."""
        def cb(future):
            r = future.result()
            # CommandBool replies with .success, SetMode with .mode_sent
            ok = getattr(r, 'success', getattr(r, 'mode_sent', False))
            self.get_logger().info(f'{label}: {"OK" if ok else "REFUSED"}')
        return cb

    # ---------------- helpers ----------------
    def publish_setpoint(self):
        """Send the current target waypoint to the drone."""
        x, y, z = self.waypoints[self.idx]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.w = 1.0     # "no rotation" (a valid quaternion)
        self.sp_pub.publish(msg)

    def distance_to_target(self):
        """3D straight-line distance from the drone to the current waypoint."""
        x, y, z = self.waypoints[self.idx]
        p = self.pose
        return math.sqrt((p.x - x)**2 + (p.y - y)**2 + (p.z - z)**2)

    def seconds_since_request(self):
        return (self.get_clock().now() - self.last_req).nanoseconds / 1e9

    # ---------------- main loop (20 Hz) ----------------
    def loop(self):
        self.publish_setpoint()          # ALWAYS stream setpoints, in every phase

        if self.phase == 'WAIT_FCU':
            if self.state.connected and self.pose is not None:
                self.get_logger().info('FCU connected, streaming setpoints...')
                self.phase = 'WARMUP'

        elif self.phase == 'WARMUP':
            self.warm += 1
            if self.warm >= 40:          # 40 ticks x 0.05 s = 2 s
                self.phase = 'ENGAGE'

        elif self.phase == 'ENGAGE':
            if self.state.mode == 'OFFBOARD' and self.state.armed:
                self.get_logger().info('OFFBOARD + armed. Flying the square.')
                self.phase = 'FLY'
                return
            if self.seconds_since_request() < 2.0:
                return                   # do not spam requests, wait 2 s between
            self.last_req = self.get_clock().now()
            if self.state.mode != 'OFFBOARD':
                req = SetMode.Request()
                req.custom_mode = 'OFFBOARD'
                self.mode_cli.call_async(req).add_done_callback(
                    self.log_result('set OFFBOARD'))
            elif not self.state.armed:
                req = CommandBool.Request()
                req.value = True
                self.arm_cli.call_async(req).add_done_callback(
                    self.log_result('arm'))

        elif self.phase == 'FLY':
            if self.distance_to_target() < self.tol:      # we have arrived
                now = self.get_clock().now()
                if self.arrive_time is None:
                    self.arrive_time = now                 # start the hold timer
                    self.get_logger().info(f'Reached waypoint {self.idx}')
                elif (now - self.arrive_time).nanoseconds / 1e9 >= self.hold:
                    self.arrive_time = None
                    if self.idx < len(self.waypoints) - 1:
                        self.idx += 1                      # next waypoint
                    else:
                        self.phase = 'LAND'                # square finished
            else:
                self.arrive_time = None                    # drifted away, reset

        elif self.phase == 'LAND':
            if not self.land_sent:
                req = SetMode.Request()
                req.custom_mode = 'AUTO.LAND'
                self.mode_cli.call_async(req).add_done_callback(
                    self.log_result('AUTO.LAND'))
                self.land_sent = True


def main():
    rclpy.init()
    node = OffboardSquare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()