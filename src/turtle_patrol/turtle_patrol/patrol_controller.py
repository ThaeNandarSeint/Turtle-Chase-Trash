"""patrol_controller node: patrols a shape, chases and collects trash.

State machine:

    PATROL --(trash appears & chase_enabled)--> CHASE
    CHASE  --(no trash left / chase disabled)--> PATROL

  * PATROL: drive to the waypoints of the current shape one after another.
  * CHASE:  drive to the nearest trash; within `catch_distance` call
            /collect_trash. When none is left, go back to PATROL.

ROS 2 ideas shown here:
  * Subscriptions (/turtle1/pose, /trash_spots) only store the latest data.
    A 20 Hz timer does the actual control. That keeps the command rate
    steady and separate from how often messages arrive.
  * Live parameters: `add_on_set_parameters_callback` validates changes
    (it can reject them), and `add_post_set_parameters_callback` applies them
    after they have been accepted.
  * A custom service (/set_shape) that changes parameters through the same
    validation path, so the two ways of changing shape can't disagree.
  * Async service calls (/collect_trash, /turtle1/set_pen), so callbacks
    never block.
"""

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from turtlesim.msg import Pose
from turtlesim.srv import SetPen

from turtle_patrol import control, shapes
from turtle_patrol_interfaces.msg import TrashSpotArray
from turtle_patrol_interfaces.srv import CollectTrash, SetShape

PATROL = 'PATROL'
CHASE = 'CHASE'

# Pen colour per state (r, g, b).
PEN_COLORS = {PATROL: (0, 200, 0), CHASE: (255, 0, 0)}

# Parameters that must be strictly positive numbers.
POSITIVE_PARAMS = (
    'size', 'linear_gain', 'angular_gain', 'max_speed',
    'catch_distance', 'waypoint_tolerance')


class PatrolController(Node):
    """Drives turtle1 along a shape and goes after trash when it appears."""

    def __init__(self):
        super().__init__('patrol_controller')

        # --- Parameters ---
        self.declare_parameter('shape', 'square')
        self.declare_parameter('size', 3.0)
        self.declare_parameter('linear_gain', 1.5)
        self.declare_parameter('angular_gain', 6.0)
        self.declare_parameter('max_speed', 2.0)
        self.declare_parameter('min_speed', 0.5)
        self.declare_parameter('catch_distance', 0.5)
        self.declare_parameter('chase_enabled', True)
        self.declare_parameter('waypoint_tolerance', 0.15)
        self.declare_parameter('control_rate', 20.0)  # Hz, read at startup only
        self.declare_parameter('use_pen_colors', True)

        # Validate the startup values too (e.g. a bad shape in YAML).
        startup_check = self.validate_params(
            self.get_parameters(['shape', *POSITIVE_PARAMS]))
        if not startup_check.successful:
            raise ValueError(f'Invalid startup parameters: {startup_check.reason}')

        # validate -> (accepted) -> apply.
        self.add_on_set_parameters_callback(self.validate_params)
        self.add_post_set_parameters_callback(self.apply_params)

        # --- State ---
        self.pose = None            # latest turtlesim Pose
        self.trash = []             # latest list of TrashSpot
        self.state = PATROL
        self.waypoints = []
        self.waypoint_index = 0
        self.collecting = None      # name of trash we asked to collect (in flight)
        self.score = 0
        self.load_params()          # copies parameters into attributes + waypoints

        # --- Communication ---
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.create_subscription(TrashSpotArray, '/trash_spots', self.on_trash, 10)
        self.collect_client = self.create_client(CollectTrash, '/collect_trash')
        self.pen_client = self.create_client(SetPen, '/turtle1/set_pen')
        self.create_service(SetShape, '/set_shape', self.on_set_shape)

        rate = self.get_parameter('control_rate').value
        self.create_timer(1.0 / rate, self.control_loop)

        self.pen_set = False  # set the pen colour once turtlesim is reachable
        self.get_logger().info(
            f'patrol_controller ready: {self.shape} (size {self.size}), '
            f'chase {"on" if self.chase_enabled else "off"}')

    # ============================================================ parameters
    def validate_params(self, params):
        """on-set callback: accept or reject proposed parameter changes.

        It runs BEFORE the new values are stored. Returning
        successful=False rejects the whole batch, and `ros2 param set`
        prints our reason.
        """
        for param in params:
            if param.name == 'shape' and not shapes.is_valid_shape(param.value):
                return SetParametersResult(
                    successful=False,
                    reason=f'Unknown shape "{param.value}". '
                           f'Valid: {", ".join(shapes.SHAPES)}')
            if param.name in POSITIVE_PARAMS and param.value <= 0:
                return SetParametersResult(
                    successful=False, reason=f'{param.name} must be > 0')
            if param.name == 'min_speed' and param.value < 0:
                return SetParametersResult(
                    successful=False, reason='min_speed must be >= 0')
            if param.name == 'size' and param.value > shapes.MAX_SIZE:
                return SetParametersResult(
                    successful=False,
                    reason=f'size must be <= {shapes.MAX_SIZE} to fit the window')
            if param.name == 'control_rate' and hasattr(self, 'state'):
                return SetParametersResult(
                    successful=False, reason='control_rate can only be set at startup')
        return SetParametersResult(successful=True)

    def apply_params(self, params):
        """post-set callback: the new values are stored, so use them now."""
        names = [p.name for p in params]
        self.get_logger().info(
            'Parameters updated: ' + ', '.join(f'{p.name}={p.value}' for p in params))
        self.load_params(regenerate=('shape' in names or 'size' in names))

    def load_params(self, regenerate=True):
        """Copy parameter values into attributes the control loop uses."""
        get = self.get_parameter
        self.shape = get('shape').value
        self.size = get('size').value
        self.linear_gain = get('linear_gain').value
        self.angular_gain = get('angular_gain').value
        self.max_speed = get('max_speed').value
        self.min_speed = get('min_speed').value
        self.catch_distance = get('catch_distance').value
        self.chase_enabled = get('chase_enabled').value
        self.waypoint_tolerance = get('waypoint_tolerance').value
        self.use_pen_colors = get('use_pen_colors').value
        if regenerate:
            self.waypoints = shapes.generate_waypoints(self.shape, self.size)
            self.waypoint_index = self.closest_waypoint_index()
            self.get_logger().debug(f'Waypoints for {self.shape}: {self.waypoints}')

    # ============================================================ /set_shape
    def on_set_shape(self, request, response):
        """Service callback: change shape (and optionally size) at runtime.

        size <= 0 in the request means "keep the current size", so
        `{shape: star}` alone works. The change goes through
        set_parameters(), so it is validated exactly like `ros2 param set`,
        and `ros2 param get` shows the new value afterwards.
        """
        new_params = [Parameter('shape', Parameter.Type.STRING, request.shape)]
        if request.size > 0:
            new_params.append(
                Parameter('size', Parameter.Type.DOUBLE, float(request.size)))

        # set_parameters_atomically: all-or-nothing, one combined result.
        result = self.set_parameters_atomically(new_params)
        response.success = result.successful
        response.message = (
            f'Now patrolling a {self.shape} of size {self.size:.2f}'
            if result.successful else result.reason)
        return response

    # ============================================================ subscriptions
    def on_pose(self, msg):
        self.pose = msg

    def on_trash(self, msg):
        # Skip the trash we're already collecting, so we don't chase it again
        # if /trash_spots was published before the spawner handled our call.
        self.trash = [s for s in msg.spots if s.name != self.collecting]

    # ============================================================ control loop
    def control_loop(self):
        """Runs at control_rate Hz: pick the target and publish a velocity."""
        if self.pose is None:
            return  # turtlesim not publishing yet
        if not self.pen_set and self.pen_client.service_is_ready():
            self.pen_set = True
            self.update_pen()

        # ---- state transitions ----
        if self.state == PATROL and self.chase_enabled and self.trash:
            self.set_state(CHASE)
        elif self.state == CHASE and (not self.chase_enabled or not self.trash):
            self.set_state(PATROL)

        # ---- pick a target for the current state ----
        if self.state == CHASE:
            target = control.nearest(self.pose.x, self.pose.y, self.trash)
            tx, ty = target.x, target.y
            if control.distance(self.pose.x, self.pose.y, tx, ty) < self.catch_distance:
                self.collect(target.name)
        else:
            tx, ty = self.waypoints[self.waypoint_index]
            if control.distance(self.pose.x, self.pose.y, tx, ty) < self.waypoint_tolerance:
                self.waypoint_index = (self.waypoint_index + 1) % len(self.waypoints)
                self.get_logger().debug(
                    f'Reached waypoint, next #{self.waypoint_index}: '
                    f'{self.waypoints[self.waypoint_index]}')
                tx, ty = self.waypoints[self.waypoint_index]

        # ---- P-controller -> Twist ----
        linear, angular = control.p_control(
            self.pose.x, self.pose.y, self.pose.theta, tx, ty,
            self.linear_gain, self.angular_gain, self.max_speed, self.min_speed)
        cmd = Twist()
        cmd.linear.x = linear    # turtlesim only uses linear.x and angular.z
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)

    def set_state(self, new_state):
        self.get_logger().info(f'State: {self.state} -> {new_state}')
        self.state = new_state
        if new_state == PATROL:
            # Rejoin the shape at the closest corner, not wherever we left off.
            self.waypoint_index = self.closest_waypoint_index()
        self.update_pen()

    def closest_waypoint_index(self):
        if self.pose is None:
            return 0
        return min(
            range(len(self.waypoints)),
            key=lambda i: control.distance(self.pose.x, self.pose.y, *self.waypoints[i]))

    # ============================================================ services out
    def collect(self, name):
        """Ask the spawner to remove `name` (only one request at a time)."""
        if self.collecting is not None:
            return
        if not self.collect_client.service_is_ready():
            self.get_logger().warn('/collect_trash not available', throttle_duration_sec=5.0)
            return
        self.collecting = name
        self.get_logger().debug(f'Caught {name}, calling /collect_trash')
        future = self.collect_client.call_async(CollectTrash.Request(name=name))
        future.add_done_callback(lambda f: self.on_collect_done(f, name))

    def on_collect_done(self, future, name):
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error(f'/collect_trash failed: {error}')
            self.collecting = None
            return
        if response.success:
            self.score = response.score
            self.get_logger().info(f'Collected {name}! Score: {self.score}')
        else:
            self.get_logger().warn(f'{name} was already gone')
        # Remove it locally now; the next control loop returns to PATROL if empty.
        self.trash = [s for s in self.trash if s.name != name]
        self.collecting = None

    def update_pen(self):
        """Set the pen colour for the current state (fire-and-forget)."""
        if not self.use_pen_colors or not self.pen_client.service_is_ready():
            return
        r, g, b = PEN_COLORS[self.state]
        self.pen_client.call_async(SetPen.Request(r=r, g=g, b=b, width=3, off=0))


def main(args=None):
    """Entry point used by the `patrol_controller` console script."""
    rclpy.init(args=args)
    node = PatrolController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C / kill: exit quietly
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())  # stop the turtle on exit
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
