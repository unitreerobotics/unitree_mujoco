"""Exercise state publication with MuJoCo, without starting DDS or threads."""

import sys
import unittest
from unittest.mock import Mock, patch

import mujoco

modules = {name: Mock() for name in (
    "pygame", "unitree_sdk2py.core.channel", "unitree_sdk2py.idl.default",
    "unitree_sdk2py.idl.unitree_go.msg.dds_", "unitree_sdk2py.utils.thread",
)}
with patch.dict(sys.modules, modules, config=Mock(ROBOT="go2")):
    import unitree_sdk2py_bridge as bridge


IMU = """
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
"""
FRAME = """
    <framepos name="frame_pos" objtype="site" objname="imu"/>
    <framelinvel name="frame_vel" objtype="site" objname="imu"/>
"""


class TestBridgeSensors(unittest.TestCase):
    def publish(self, sensors):
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><site name="imu"/></worldbody>'
            f'<sensor>{sensors}</sensor></mujoco>'
        )
        data = mujoco.MjData(model)
        data.sensordata[:] = range(1, model.nsensordata + 1)
        sim = bridge.UnitreeSdk2Bridge(model, data)
        sim.low_state.imu_state = Mock(quaternion=[0]*4, gyroscope=[0]*3, accelerometer=[0]*3)
        sim.high_state.position = [0]*3
        sim.high_state.velocity = [0]*3
        sim.PublishLowState()
        sim.PublishHighState()
        return sim.low_state.imu_state, sim.high_state

    def test_imu_only(self):
        imu, state = self.publish(IMU)
        self.assertEqual(imu.quaternion, [1, 2, 3, 4])
        self.assertEqual(imu.gyroscope, [5, 6, 7])
        self.assertEqual(imu.accelerometer, [8, 9, 10])
        self.assertEqual(state.position, [0, 0, 0])

    def test_frame_only(self):
        imu, state = self.publish(FRAME)
        self.assertEqual(imu.quaternion, [0, 0, 0, 0])
        self.assertEqual(state.position, [1, 2, 3])
        self.assertEqual(state.velocity, [4, 5, 6])

    def test_frame_before_imu(self):
        imu, state = self.publish(FRAME + IMU)
        self.assertEqual(state.position, [1, 2, 3])
        self.assertEqual(imu.quaternion, [7, 8, 9, 10])
