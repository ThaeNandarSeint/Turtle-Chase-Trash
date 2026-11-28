"""trash_spawner node.

Responsibilities:
  * Every ``spawn_period`` seconds, spawn a "trash" turtle at a random spot
    (calls turtlesim's /spawn service), up to ``max_trash`` at once.
  * Publish the list of live trash on /trash_spots at 2 Hz.
  * Serve /collect_trash: kill the named turtle (turtlesim's /kill), drop it
    from the list, bump the score and return it.

Key ROS 2 idea used here: *asynchronous service clients*. A callback (timer,
service, subscription) must never block waiting for another service, because
with the default single-threaded executor the reply could only be processed
by the very thread that is blocked -> deadlock. Instead we ``call_async()``,
get a Future, and attach a ``done callback`` that runs later when the reply
arrives.
"""

import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtlesim.srv import Kill, Spawn

from turtle_patrol_interfaces.msg import TrashSpot, TrashSpotArray
from turtle_patrol_interfaces.srv import CollectTrash

# turtlesim's window is 11.088889 x 11.088889 world units, origin bottom-left.
WORLD_SIZE = 11.088889


class TrashSpawner(Node):
    """Spawns trash turtles, publishes where they are, removes them on request."""

    def __init__(self):
        super().__init__('trash_spawner')

        # --- Parameters (defaults here; override from YAML / command line) ---
        self.declare_parameter('spawn_period', 3.0)   # seconds between spawns
        self.declare_parameter('max_trash', 5)        # max trash alive at once
        self.declare_parameter('wall_margin', 1.0)    # keep this far from walls
        self.declare_parameter('publish_rate', 2.0)   # Hz for /trash_spots

        spawn_period = self.get_parameter('spawn_period').value
        publish_rate = self.get_parameter('publish_rate').value

        # --- State ---
        self.trash = {}          # name -> (x, y) of trash that really exists
        self.pending_spawns = 0  # /spawn requests sent but not answered yet
        self.next_id = 1         # used to build names trash_1, trash_2, ...
        self.score = 0

        # --- Service clients (we call turtlesim) ---
        self.spawn_client = self.create_client(Spawn, '/spawn')
        self.kill_client = self.create_client(Kill, '/kill')

        # --- Publisher ---
        # Queue depth 10: how many outgoing messages to buffer if the network
        # is slow. Plenty for a 2 Hz topic.
        self.spots_pub = self.create_publisher(TrashSpotArray, '/trash_spots', 10)

        # --- Service server (others call us) ---
        self.collect_srv = self.create_service(
            CollectTrash, '/collect_trash', self.on_collect_trash)

        # --- Timers ---
        self.spawn_timer = self.create_timer(spawn_period, self.on_spawn_timer)
        self.publish_timer = self.create_timer(1.0 / publish_rate, self.publish_spots)

        self.get_logger().info(
            f'trash_spawner ready: one trash every {spawn_period:.1f}s, '
            f'max {self.get_parameter("max_trash").value}')

    # ------------------------------------------------------------------ spawn
    def on_spawn_timer(self):
        """Timer callback: maybe request one new trash turtle."""
        max_trash = self.get_parameter('max_trash').value
        if len(self.trash) + self.pending_spawns >= max_trash:
            self.get_logger().debug('Max trash reached, not spawning')
            return

        # service_is_ready() is a non-blocking check (unlike wait_for_service).
        if not self.spawn_client.service_is_ready():
            self.get_logger().warn(
                'Waiting for /spawn (is turtlesim running?)',
                throttle_duration_sec=5.0)
            return

        margin = self.get_parameter('wall_margin').value
        request = Spawn.Request()
        request.x = random.uniform(margin, WORLD_SIZE - margin)
        request.y = random.uniform(margin, WORLD_SIZE - margin)
        request.theta = random.uniform(-3.14159, 3.14159)
        request.name = f'trash_{self.next_id}'
        self.next_id += 1

        self.pending_spawns += 1
        future = self.spawn_client.call_async(request)
        # The lambda captures `request` so the callback knows what we asked for.
        future.add_done_callback(lambda f: self.on_spawn_done(f, request))

    def on_spawn_done(self, future, request):
        """Runs when turtlesim answers our /spawn request."""
        self.pending_spawns -= 1
        try:
            response = future.result()
        except Exception as error:  # e.g. name already taken in turtlesim
            self.get_logger().error(f'Spawn of {request.name} failed: {error}')
            return

        self.trash[response.name] = (request.x, request.y)
        self.get_logger().info(
            f'Spawned {response.name} at ({request.x:.2f}, {request.y:.2f}) '
            f'[{len(self.trash)} alive]')
        self.publish_spots()  # tell listeners right away instead of waiting

    # ---------------------------------------------------------------- publish
    def publish_spots(self):
        """Publish every live trash turtle as a TrashSpotArray."""
        msg = TrashSpotArray()
        msg.spots = [
            TrashSpot(name=name, x=float(x), y=float(y))
            for name, (x, y) in self.trash.items()
        ]
        self.spots_pub.publish(msg)

    # ---------------------------------------------------------------- collect
    def on_collect_trash(self, request, response):
        """Service callback for /collect_trash.

        A service callback must fill in and return `response` immediately, so
        we do NOT wait for /kill to finish. We remove the trash from our list
        right away (so nobody chases it again) and let /kill run in the
        background.
        """
        if request.name not in self.trash:
            self.get_logger().warn(f'collect_trash: unknown trash "{request.name}"')
            response.success = False
            response.score = self.score
            return response

        del self.trash[request.name]
        self.score += 1

        if self.kill_client.service_is_ready():
            future = self.kill_client.call_async(Kill.Request(name=request.name))
            future.add_done_callback(lambda f: self.on_kill_done(f, request.name))
        else:
            self.get_logger().error('/kill not available; turtle stays on screen')

        self.get_logger().info(f'Collected {request.name}! Score: {self.score}')
        self.publish_spots()

        response.success = True
        response.score = self.score
        return response

    def on_kill_done(self, future, name):
        """Runs when turtlesim answers our /kill request."""
        try:
            future.result()
            self.get_logger().debug(f'Killed {name}')
        except Exception as error:
            self.get_logger().error(f'Kill of {name} failed: {error}')


def main(args=None):
    """Entry point used by the `trash_spawner` console script."""
    rclpy.init(args=args)
    node = TrashSpawner()
    try:
        rclpy.spin(node)  # process callbacks until Ctrl+C
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C / kill: exit quietly
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
