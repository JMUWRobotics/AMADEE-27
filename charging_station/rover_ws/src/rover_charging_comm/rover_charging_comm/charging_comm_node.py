"""Rover side of the communication with the charging station.

The docking process (not part of this package) calls one ROS service per message of
WIFI_diagram.md; the node sends the message to the station over MQTT, waits for the answer
and returns it in the response.
"""
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from geometry_msgs.msg import Transform
from rover_charging_interfaces.srv import (
    CompleteCharging, ReportConnected, ReportUndocked, RequestCharge, CancelCharging)

from .charging_client import ChargingClient, ClientConfig, Outcome

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # older rclpy
    class ExternalShutdownException(Exception):
        pass


def _abort_on_shutdown():
    """A blocking exchange with the station ends early when the node is shut down."""
    return not rclpy.ok()


class ChargingCommNode(Node):
    def __init__(self):
        super().__init__('charging_comm')

        cfg = ClientConfig(
            rover_id=self.declare_parameter('rover_id', 'rover_1').value,
            topic_prefix=self.declare_parameter('topic_prefix', 'charging').value,
            response_timeout_s=self.declare_parameter('response_timeout_s', 5.0).value,
            host=self.declare_parameter('mqtt_host', '192.168.0.10').value,
            port=self.declare_parameter('mqtt_port', 1883).value,
            username=self.declare_parameter('mqtt_username', '').value,
            password=self.declare_parameter('mqtt_password', '').value,
            keepalive_s=self.declare_parameter('mqtt_keepalive_s', 10).value,
        )
        # used by request_charge when the request has voltage / current 0
        self._default_voltage = self.declare_parameter('default_voltage', 24.0).value
        self._default_current = self.declare_parameter('default_current', 5.0).value

        # session, guarded by _lock. The lock is held during a whole service call (also while
        # waiting for the station), so concurrent calls are served one after the other.
        self._lock = threading.Lock()
        self._slot_id = -1

        # Raises ValueError for an unusable rover_id / topic_prefix.
        self._client = ChargingClient(cfg, log=lambda text: self.get_logger().info(text))

        self.create_service(RequestCharge, 'charging/request_charge',
                            self._guarded(self._on_request_charge))
        self.create_service(ReportConnected, 'charging/report_connected',
                            self._guarded(self._on_report_connected))
        self.create_service(CompleteCharging, 'charging/complete',
                            self._guarded(self._on_complete))
        self.create_service(ReportUndocked, 'charging/report_undocked',
                            self._guarded(self._on_report_undocked))
        self.create_service(CancelCharging, 'charging/cancel',
                            self._guarded(self._on_cancel))
        self.get_logger().info('charging communication ready')

    def destroy_node(self):
        self._client.close()
        super().destroy_node()

    # ------------------------------------------------------------------ helpers

    def _guarded(self, handler):
        """Serializes the calls and keeps an exception from ending the executor."""
        def callback(request, response):
            with self._lock:
                try:
                    handler(request, response)
                except Exception as e:  # noqa: BLE001
                    self.get_logger().error('%s failed: %r' % (handler.__name__, e))
                    if hasattr(response, 'result_code'):
                        response.success = False
                        response.result_code = type(response).RESULT_COMMUNICATION_ERROR
                        response.message = 'internal error: %r' % (e,)
            return response
        return callback

    @staticmethod
    def _fill_result(response, result):
        """Fills success / result_code / message of any of the four responses."""
        cls = type(response)
        response.result_code = {
            Outcome.OK: cls.RESULT_OK,
            Outcome.REJECTED: cls.RESULT_REJECTED_BY_STATION,
            Outcome.COMM_ERROR: cls.RESULT_COMMUNICATION_ERROR,
            Outcome.ABORTED: cls.RESULT_COMMUNICATION_ERROR,
        }[result.outcome]
        response.success = result.outcome is Outcome.OK
        response.message = result.message

    # ------------------------------------------------------------------ services

    # ChargingRequest -> "Slot denied" / "Slot assigned" (with ArUco id and adapter pose)
    def _on_request_charge(self, request, response):
        response.slot_id = -1
        response.aruco_ids = []
        response.adapter_transforms = []
        response.retry_after_s = 0.0
        
        voltage = request.voltage or self._default_voltage   # 0 = not specified
        current = request.current or self._default_current
        if not (math.isfinite(voltage) and math.isfinite(current) and voltage > 0 and voltage < 50 and current > 0 and current <= 20):
            response.success = False
            response.result_code = RequestCharge.Response.RESULT_INVALID_ARGUMENT
            response.message = 'voltage and current must be positive numbers and smaller than 50V and 20A (got %r V, %r A)' % (
                voltage, current)
            return

        result = self._client.request_slot(voltage, current, _abort_on_shutdown)
        self._fill_result(response, result)
        if result.outcome is Outcome.REJECTED:  # "Keine Kapazität frei"
            response.retry_after_s = float(result.retry_after_s)
        if result.outcome is not Outcome.OK:
            self.get_logger().warning('charge request failed: ' + response.message)
            return
        
        transforms = []
        for item in (result.adapter_transforms or []):
            tx, ty, tz, rx, ry, rz, rw = item
            tf = Transform()
            tf.translation.x = float(tx)
            tf.translation.y = float(ty)
            tf.translation.z = float(tz)
            tf.rotation.x = float(rx)
            tf.rotation.y = float(ry)
            tf.rotation.z = float(rz)
            tf.rotation.w = float(rw)
            transforms.append(tf)
        
        response.slot_id = result.slot_id
        response.adapter_transform = transforms
        response.aruco_ids = [int(x) for x in (result.aruco_ids or [])]
        self.get_logger().info('station assigned slot %d (ArUco id %d) for %g V, %g A'
                               % (result.slot_id, result.aruco_id, voltage, current))

    # Connected -> "Connection confirmed" / "Connection not present" (with retry_after_s)
    def _on_report_connected(self, request, response):
        response.retry_after_s = 0.0
        result = self._client.report_connected(self._slot_id, _abort_on_shutdown)
        self._fill_result(response, result)
        if result.outcome is Outcome.OK:
            self.get_logger().info('station confirmed the connection, charging')
        elif result.outcome is Outcome.REJECTED:
            # "Connection nicht vorhanden": stay in SLOT_ASSIGNED, the rover docks again
            response.retry_after_s = float(result.retry_after_s)
            self.get_logger().warning('no connection at the adapter: ' + result.message)
        else:
            self.get_logger().warning('report_connected failed: ' + response.message)

    # Charging complete -> "Station lowers the current" / "Communication error"
    def _on_complete(self, request, response):
        result = self._client.send_complete(self._slot_id, _abort_on_shutdown)
        self._fill_result(response, result)
        if result.outcome is Outcome.OK:
            self.get_logger().info('station acknowledged: charging completed')
        else:
            self.get_logger().warning('complete failed: ' + response.message)

    # Rover undocked -> "Station confirms undock" / "Communication error"
    def _on_report_undocked(self, request, response):
        result = self._client.confirm_undocked(self._slot_id, _abort_on_shutdown)
        self._fill_result(response, result)
        if result.outcome is Outcome.OK:
            self.get_logger().info('station acknowledged: session over')
        elif result.outcome is Outcome.REJECTED:
            self.get_logger().warning('station rejected the undock report: ' + result.message)
        else:
            self.get_logger().warning('report_undocked failed: ' + response.message)

    def _on_cancel(self, request, response):
        result = self._client.cancel_charging(request.slot_id, _abort_on_shutdown)
        self._fill_result(response, result)
        if result.outcome is Outcome.OK:
            self.get_logger().info('station acknowledged: charging cancelled')
        elif result.outcome is Outcome.REJECTED:
            self.get_logger().warning('station rejected the cancel request: ' + result.message)
        else:
            self.get_logger().warning('cancel failed: ' + response.message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ChargingCommNode()
        # A service call blocks until the station has answered, so a second call waits for the
        # first one; the MQTT library has its own thread, a single executor thread is enough.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:  # noqa: BLE001  e.g. an unusable rover_id
        rclpy.logging.get_logger('charging_comm').fatal(str(e))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
