from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from xbot2_py_mujoco import mj_xbot2_bridge


def test_imu_state_reads_sensor_addresses_not_scaled_ids(monkeypatch):
    # Sensors before the IMU's are not 3 values wide, so sensor id * 3 is not their address.
    model = mujoco.MjModel.from_xml_string('''<mujoco>
      <worldbody><body><joint name="hinge" type="hinge" axis="0 1 0"/>
        <geom type="sphere" size=".02" mass="1"/>
        <site name="imu" pos="0 0 0"/></body></worldbody>
      <actuator><motor name="hinge" joint="hinge"/></actuator>
      <sensor>
        <jointpos joint="hinge"/>
        <jointvel joint="hinge"/>
        <gyro site="imu" name="gyro"/>
        <accelerometer site="imu" name="acc"/>
      </sensor>
    </mujoco>''')
    data = mujoco.MjData(model)
    data.qvel[0] = 2.0
    mujoco.mj_forward(model, data)

    server = SimpleNamespace(command=SimpleNamespace(joints=None, stamp_rx_feedback=0))
    monkeypatch.setattr(mj_xbot2_bridge, 'BridgeServer', lambda *args: server)
    bridge = mj_xbot2_bridge.MjXbot2Bridge('test', model, data)

    state = bridge._get_imu_state('imu')
    gyro = data.sensor('gyro').data
    acc = data.sensor('acc').data
    assert np.linalg.norm(gyro) == pytest.approx(2.0)
    assert state.ang_vel_b == pytest.approx(gyro)
    assert state.lin_acc_b == pytest.approx(acc)
    # a copy: later steps must not change a state already read
    mujoco.mj_step(model, data)
    assert state.ang_vel_b == pytest.approx(gyro)
