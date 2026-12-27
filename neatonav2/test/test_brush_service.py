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
    rclpy = MagicMock()
    rclpy.node.Node = object
    modules = {
        'neatonav2': package,
        'neatonav2.neato_driver': driver,
        'rclpy': rclpy,
        'rclpy.node': rclpy.node,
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


if __name__ == '__main__':
    unittest.main()
