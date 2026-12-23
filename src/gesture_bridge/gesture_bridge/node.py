import os
import re
import queue
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String, Bool, Empty
from control_msgs.action import FollowJointTrajectory
from ament_index_python.packages import get_package_share_directory


class GestureBridge(Node):
    """Bridge node for mapping agent gestures to robot gestures."""

    def __init__(self):
        super().__init__('gesture_bridge')

        # Declare parameters
        self.declare_parameter('config_file', 'emotion_gesture_map.yaml')
        self.declare_parameter('timeout', 2.0)

        # Subscribe to Agent request
        self.request_sub = self.create_subscription(
            String,
            '/agent_gesture/request',
            self.on_request,
            10
        )

        # Publish to robot
        self.robot_pub = self.create_publisher(
            String,
            '/robot_gesture/play',
            10
        )

        # === Phase 2: Fault Tolerance Enhancements ===

        # State management
        self.robot_online = False
        self.is_playing = False
        self.pending_gestures = queue.Queue(maxsize=10)
        self.action_client = None

        # Status publisher (robot online/offline)
        self.status_pub = self.create_publisher(Bool, '/robot_gesture/status', 10)

        # Stop command subscription
        self.stop_sub = self.create_subscription(
            Empty,
            '/robot_gesture/stop',
            self.on_stop,
            10
        )

        # Heartbeat timer (check every 5 seconds)
        self.create_timer(5.0, self.check_heartbeat)

        # Queue processing timer (check every 0.5 seconds)
        self.create_timer(0.5, self.process_queue)

        # Initialize Action Client
        self._init_action_client()

        # Load mapping configuration
        self.emotion_map = self.load_config()

        # Action names the gesture agent may emit directly (nod/thinking/...)
        self.valid_gestures = {'nod', 'thinking', 'shake_head', 'breathing', 'none'}

        # Check dependencies
        self.check_dependencies()

        self.get_logger().info('GestureBridge node initialized with fault tolerance')

    def _init_action_client(self):
        """Initialize the Action Client for heartbeat detection."""
        try:
            self.action_client = ActionClient(
                self,
                FollowJointTrajectory,
                '/sgr532/arm_controller/follow_joint_trajectory'
            )
            self.get_logger().info('Action Client initialized')
        except Exception as e:
            self.get_logger().warn(f'Failed to create Action Client: {e}')
            self.action_client = None

    def load_config(self):
        """Load emotion-to-gesture mapping configuration."""
        config_file = self.get_parameter('config_file').value

        try:
            # Try to get package share directory
            package_share = get_package_share_directory('gesture_bridge')
            config_path = os.path.join(package_share, 'config', config_file)
        except Exception:
            # Fallback to relative path from workspace
            ws_root = os.path.expanduser('~/Music/sagittarius_humble_ws/src/gesture_bridge')
            config_path = os.path.join(ws_root, 'config', config_file)

        if not os.path.exists(config_path):
            self.get_logger().warn(f'Config file not found: {config_path}, using defaults')
            return self._get_default_map()

        with open(config_path, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)

        self.get_logger().info(f'Loaded config from: {config_path}')
        return config

    def _get_default_map(self):
        """Get default emotion mapping."""
        return {
            'intent': {
                'praise': ['nod'],
                'greet': ['nod'],
                'goodbye': ['nod'],
                'ask_help': ['thinking'],
            },
            'emotion': {
                'happy': ['nod', 'breathing'],
                'thinking': ['thinking'],
                'confused': ['shake_head'],
            },
            'keywords': {
                '太棒了|真好|优秀|点赞': 'nod',
                '怎么办|如何|怎么': 'thinking',
                '不知道|不懂': 'shake_head',
                '你好|您好': 'nod',
                '再见|拜拜': 'nod',
            }
        }

    def check_dependencies(self):
        """Check if Action Server is available with timeout."""
        timeout = self.get_parameter('timeout').value
        self.get_logger().info(f'Checking dependencies with timeout: {timeout}s')

        # Check Action Server availability
        if self.action_client is not None:
            # Wait for server with timeout
            self.action_client.wait_for_server(timeout_sec=timeout)
            is_available = self.action_client.server_is_ready()
            self._update_robot_status(is_available)
            status_str = 'online' if is_available else 'offline'
            self.get_logger().info(f'Action Server status: {status_str}')
        else:
            self.get_logger().warn('Action Client not initialized')
            self._update_robot_status(False)

    # === Phase 2: Heartbeat Detection ===

    def check_heartbeat(self):
        """Check robot arm online status via Action Server availability."""
        if self.action_client is None:
            self._update_robot_status(False)
            return

        # Check if action server is available
        is_available = self.action_client.server_is_ready()

        if is_available != self.robot_online:
            status_str = 'online' if is_available else 'offline'
            self.get_logger().info(f'Robot arm status changed: {status_str}')

        self._update_robot_status(is_available)

    def _update_robot_status(self, online: bool):
        """Update and publish robot online status."""
        self.robot_online = online
        status_msg = Bool()
        status_msg.data = online
        self.status_pub.publish(status_msg)

    # === Phase 2: Stop Command Handler ===

    def on_stop(self, msg):
        """Handle stop command to interrupt current gesture."""
        self.is_playing = False
        # Also flush pending gestures: a stop must mean "stop everything",
        # otherwise queued gestures still play later when the arm comes online.
        flushed = 0
        while True:
            try:
                self.pending_gestures.get_nowait()
                flushed += 1
            except queue.Empty:
                break
        self.get_logger().info(
            f'Received stop command, gesture interrupted'
            + (f', flushed {flushed} pending gesture(s)' if flushed else '')
        )

    # === Phase 2: Message Queue Processing ===

    def process_queue(self):
        """Process buffered gesture requests when robot is back online."""
        if not self.robot_online or self.is_playing:
            return

        # Try to get next gesture from queue
        try:
            gesture = self.pending_gestures.get_nowait()
            self.is_playing = True
            self._play_gesture(gesture)
        except queue.Empty:
            pass  # No pending gestures

    def _play_gesture(self, gesture: str):
        """Play a gesture to the robot."""
        if not gesture:
            self.is_playing = False
            return

        self.robot_pub.publish(String(data=gesture))
        self.get_logger().info(f'Playing gesture: {gesture}')

        # Mark as not playing after a short delay (simulated gesture duration)
        # In production, this would be handled by action feedback
        def reset_playing():
            if self.is_playing:
                self.is_playing = False
                self.get_logger().info(f'Gesture completed: {gesture}')

        # Use a timer to simulate gesture completion (1 second)
        # In real implementation, this would wait for action feedback
        self.create_timer(1.0, reset_playing)

    # === Main Request Handler ===

    def on_request(self, msg):
        """Receive request and forward to robot."""
        request_data = msg.data
        self.get_logger().info(f'Received gesture request: {request_data}')

        gesture = self.map_to_gesture(request_data)
        if gesture:
            # Phase 2: Fallback logic - handle offline gracefully
            if not self.robot_online:
                self._queue_gesture(gesture)
            else:
                if not self.is_playing:
                    self.is_playing = True
                    self._play_gesture(gesture)
                else:
                    # Robot busy, queue the gesture
                    self._queue_gesture(gesture)
        elif self.is_explicit_none(request_data):
            # The gesture agent deliberately signalled "no gesture for this message".
            # This is a valid outcome, not a mapping failure.
            self.get_logger().info(f'No gesture requested (explicit none): {request_data}')
        else:
            self.get_logger().warn(f'Could not map request: {request_data}')

    def is_explicit_none(self, request_data: str) -> bool:
        """True when the payload is exactly the explicit 'none' action."""
        return bool(request_data) and request_data.strip().lower() == 'none'

    def _queue_gesture(self, gesture: str):
        """Add gesture to pending queue (for offline or busy state)."""
        if self.pending_gestures.full():
            self.get_logger().warn('Gesture queue full, dropping gesture')
            return

        # Deduplicate: while the robot is offline the same gesture can pile up
        # (e.g. one "nod" per heartbeat), and the robot would then play a burst
        # of identical motions once it comes back online. Keep only the newest
        # occurrence of each pending gesture.
        # NOTE: do NOT hold pending_gestures.mutex here — get_nowait()/put_nowait()
        # acquire that non-reentrant lock themselves, so holding it would deadlock.
        pending = []
        while True:
            try:
                pending.append(self.pending_gestures.get_nowait())
            except queue.Empty:
                break
        pending = [item for item in pending if item != gesture]
        for item in pending:
            self.pending_gestures.put_nowait(item)

        self.pending_gestures.put(gesture)
        self.get_logger().info(f'Gesture queued (offline/busy): {gesture}, queue size: {self.pending_gestures.qsize()}')

    def map_to_gesture(self, request_data: str) -> str:
        """Map request data to gesture."""
        if not request_data:
            return ''

        request_data = request_data.strip()

        # 0) Direct action name (nod / thinking / shake_head / breathing / none)
        # The gesture agent already does the emotion analysis and outputs an action
        # name, so honour it directly instead of forcing it to smuggle an intent
        # token through the free-text payload.
        direct = request_data.lower()
        if direct in self.valid_gestures:
            return '' if direct == 'none' else direct

        # Check if it's a keyword match first
        keywords = self.emotion_map.get('keywords', {})
        for pattern, gesture in keywords.items():
            if re.search(pattern, request_data):
                return gesture

        # Check intent mapping
        intent_map = self.emotion_map.get('intent', {})
        for intent, gestures in intent_map.items():
            if intent in request_data:
                return gestures[0] if gestures else ''

        # Check emotion mapping
        emotion_map = self.emotion_map.get('emotion', {})
        for emotion, gestures in emotion_map.items():
            if emotion in request_data:
                return gestures[0] if gestures else ''

        # No mapping found
        return ''


def main(args=None):
    rclpy.init(args=args)
    node = GestureBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
