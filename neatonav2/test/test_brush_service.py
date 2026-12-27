import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, patch


def load_node():
    package = types.ModuleType('neatonav2')
    package.__path__ = []
    driver = types.ModuleType('neatonav2.neato_driver')
    driver.SetMotorBrush = MagicMock()
    driver.GetAnalogSensors = MagicMock()
    driver.GetDigitalSensors = MagicMock()
    driver.GetAccel = MagicMock()
    driver.GetCharger = MagicMock()
    rclpy = MagicMock()
    rclpy.node.Node = object
    modules = {
        'neatonav2': package,
        'neatonav2.neato_driver': driver,
        'rclpy': rclpy,
        'rclpy.node': rclpy.node,
        'diagnostic_msgs': MagicMock(),
        'diagnostic_msgs.msg': MagicMock(),
        'nav_msgs': MagicMock(),
        'nav_msgs.msg': MagicMock(),
        'tf2_ros': MagicMock(),
        'tf2_ros.transform_broadcaster': MagicMock(),
        'geometry_msgs': MagicMock(),
        'geometry_msgs.msg': MagicMock(),
        'neato_interfaces': MagicMock(),
        'neato_interfaces.srv': MagicMock(),
        'sensor_msgs': MagicMock(),
        'sensor_msgs.msg': MagicMock(),
        'std_msgs': MagicMock(),
        'std_msgs.msg': MagicMock(),
        'serial': MagicMock(),
        'numpy': MagicMock(),
    }
    path = Path(__file__).resolve().parents[1] / 'neatonav2' / 'neato_node.py'
    spec = importlib.util.spec_from_file_location('neatonav2.neato_node', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class BrushServiceTest(unittest.TestCase):
    def setUp(self):
        self.module = load_node()
        self.node = self.module.neato_node.__new__(self.module.neato_node)
        self.node.pending_brush = None

    def request(self, enabled):
        response = types.SimpleNamespace(success=False)
        result = self.node.brush_srv_callback(
            types.SimpleNamespace(brush_enable=enabled), response)
        self.assertIs(result, response)
        self.assertTrue(response.success)

    def test_service_is_registered(self):
        self.node.create_service = MagicMock()
        self.node.init_brush_service()
        self.node.create_service.assert_called_once_with(
            self.module.BrushOnOff, 'brush',
            self.node.brush_srv_callback,
            qos_profile=self.module.rclpy.qos.qos_profile_services_default)

    def test_requests_are_deferred_and_sent_once(self):
        for enabled, rpm in ((True, 1200), (False, None)):
            with self.subTest(enabled=enabled):
                self.module.SetMotorBrush.reset_mock()
                self.request(enabled)
                self.module.SetMotorBrush.assert_not_called()
                self.node.handle_brush()
                self.node.handle_brush()
                self.module.SetMotorBrush.assert_called_once_with(enabled, rpm)

    def test_latest_pending_request_wins(self):
        self.request(True)
        self.request(False)
        self.node.handle_brush()
        self.module.SetMotorBrush.assert_called_once_with(False, None)

    def test_failed_command_remains_pending(self):
        self.request(True)
        self.module.SetMotorBrush.side_effect = OSError('serial error')
        with self.assertRaises(OSError):
            self.node.handle_brush()
        self.assertIs(self.node.pending_brush, True)

    def test_main_loop_dispatches_after_service_callback(self):
        rclpy = self.module.rclpy
        rclpy.ok.side_effect = [True, False]
        rclpy.spin_once.side_effect = lambda *args, **kwargs: self.request(True)
        self.node.useOdom = False
        self.node.useLaser = False
        self.node.publish_sensors = MagicMock()
        self.node.handle_cmd_vel = MagicMock()
        self.node.destroy_node = MagicMock()
        self.module.SetLED = MagicMock()
        self.module.SetLDSRotation = MagicMock()
        self.module.TestMode = MagicMock()
        self.module.PlaySound = MagicMock()
        self.module.BacklightStatus = MagicMock()
        self.module.ButtonColors = MagicMock()
        self.module.Sounds = MagicMock()
        with patch.object(self.module, 'neato_node', return_value=self.node):
            self.module.main()
        self.module.SetMotorBrush.assert_called_once_with(True, 1200)
        self.node.publish_sensors.assert_called_once()


class SensorPublisherTest(unittest.TestCase):
    def setUp(self):
        self.module = load_node()

        class RangeMessage:
            INFRARED = 1

            def __init__(self):
                self.header = types.SimpleNamespace()

        self.module.Range = RangeMessage

        class ImuMessage:
            def __init__(self):
                self.header = types.SimpleNamespace()
                self.orientation_covariance = [0.0] * 9
                self.angular_velocity_covariance = [0.0] * 9
                self.linear_acceleration_covariance = [0.0] * 9
                self.linear_acceleration = [0.0] * 3

        self.module.Imu = ImuMessage
        self.node = self.module.neato_node.__new__(self.module.neato_node)
        self.publishers = {}

        def create_publisher(msg_type, topic, qos):
            return self.publishers.setdefault(topic, MagicMock())

        self.node.create_publisher = MagicMock(
            side_effect=create_publisher)
        self.node.get_parameter = MagicMock(
            return_value=types.SimpleNamespace(
                get_parameter_value=lambda: types.SimpleNamespace(
                    string_value='base_link')))
        self.node.get_clock = MagicMock(
            return_value=types.SimpleNamespace(
                now=lambda: types.SimpleNamespace(
                    to_msg=lambda: 'test-stamp')))
        self.node.init_sensors()

    def test_publishes_battery_imu_ranges_temperatures_and_raw_analog(self):
        self.module.GetAnalogSensors.return_value = {
            'BatteryVoltageInmV': 3792,
            'CurrentInmA': 87,
            'WallSensorInMM': 40,
            'LeftDropInMM': 71,
            'RightDropInMM': 65,
            'BatteryTemp0InC': 28,
        }
        self.module.GetDigitalSensors.return_value = {}
        self.module.GetAccel.return_value = {
            'XInG': 0.024, 'YInG': 0.016, 'ZInG': 1.016}
        self.module.GetCharger.return_value = {
            'FuelPercent': 75, 'ChargingActive': True}

        self.node.publish_sensors()

        battery = self.publishers['/battery_state'].publish.call_args.args[0]
        self.assertEqual(battery.voltage, 3.792)
        self.assertEqual(battery.current, 0.087)
        self.assertEqual(battery.percentage, 0.75)
        self.assertTrue(battery.present)
        imu = self.publishers['/imu/data'].publish.call_args.args[0]
        self.assertAlmostEqual(
            imu.linear_acceleration[2], 1.016 * 9.80665)
        wall = self.publishers['/range/wall'].publish.call_args.args[0]
        self.assertEqual(wall.range, 0.04)
        temperature = self.publishers[
            '/battery/temperature_0'].publish.call_args.args[0]
        self.assertEqual(temperature.temperature, 28.0)
        self.publishers['/neato/analog_sensors'].publish.assert_called_once()

    def test_publishes_digital_inputs_and_active_low_bumpers(self):
        self.module.GetAnalogSensors.return_value = {}
        self.module.GetDigitalSensors.return_value = {
            'LSIDEBIT': True, 'LFRONTBIT': False, 'SNSR_DUSTBIN_IS_IN': True}
        self.module.GetAccel.return_value = {}
        self.module.GetCharger.return_value = {}

        self.node.publish_sensors()

        self.publishers['/bumper/left_side'].publish.assert_called_once()
        bumper = self.publishers[
            '/bumper/left_front'].publish.call_args.args[0]
        self.assertTrue(bumper.data)
        digital = self.publishers[
            '/sensors/digital/snsr_dustbin_is_in'].publish.call_args.args[0]
        self.assertTrue(digital.data)


if __name__ == '__main__':
    unittest.main()
