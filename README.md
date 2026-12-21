# T701-HT SDK

[简体中文](README_CN.md)

These commands target Ubuntu 22.04 (x86_64) and Python 3.10. Run them from the SDK root containing `motor_whl/`, `requirements.txt` and `scripts/`.

## 1. Set up the environment

If you don't have Conda, install Miniforge.

```bash
wget "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
bash Miniforge3-$(uname)-$(uname -m).sh
```

After initializing Conda, open a new terminal and return to the SDK root. **Run the next command only when creating a new environment.**

```bash
conda create -n t701-ht python=3.10 pip
```

If you already have a Python 3.10 environment named `t701-ht`, start here. Activate it and install the bundled Linux driver for your CPU architecture (`x86_64` or `aarch64`) and the dependencies.

```bash
conda activate t701-ht
python -I -m pip install "./motor_whl/hightorque_robot-6.1.1-cp310-cp310-linux_$(uname -m).whl"
python -I -m pip install -r requirements.txt
```

Check the dependencies, driver version and default URDF with the arms disconnected. Expect `hightorque-robot 6.1.1, URDF nq=14`.

```bash
python -I -m pip check
python -I - <<'PYTHON'
from importlib.metadata import version
import hightorque_robot, numpy, osqp, pinocchio, scipy, yaml

driver = version("hightorque-robot")
if driver != "6.1.1":
    raise SystemExit(f"Expected hightorque-robot 6.1.1, got {driver}")
model = pinocchio.buildModelFromUrdf("T701-HT_URDF/urdf/T701-HT.urdf")
print(f"hightorque-robot {driver}, URDF nq={model.nq}")
PYTHON
```

The existing demos use [T701-HT.urdf](T701-HT_URDF/urdf/T701-HT.urdf). The separate [T701-HT-gripper.urdf](T701-HT_URDF/urdf/T701-HT-gripper.urdf) model has movable gripper fingers for visualization and offline modeling.

## 2. Check the connections

1. Connect the power supply.

   ![Power connection](images/power-connection.jpg)

2. Press the round power button.
3. Connect the computer to the mainboard's USB-C port with a USB data cable.

   ![Mainboard USB-C connection](images/type-c-mainboard.jpg)

Connect the left arm to CAN1 and the right arm to CAN2. The [communication board firmware](hightorque_robot-v6.1.1/README.md) must be **6.0.0 or later**. The following command reads system device information without opening serial ports. Look for the `DEVNAME` entries with vendor ID `caf1` and product ID `ffff`.

```bash
for port in /dev/ttyACM* /dev/ttyUSB*; do
    [ -c "$port" ] || continue
    udevadm info --query=property --name="$port" | grep -E '^(DEVNAME|ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_USB_INTERFACE_NUM)='
done
```

If no ports match, check power and the USB data cable. The driver assigns `canport_id` by enumeration order. The left arm uses the first matching port and the right arm uses the second. Even a right-arm-only test requires two matching ports. The driver does not bind by USB serial number. The order may change after reconnecting a board or when multiple boards are present.

If Ubuntu reports a serial port permission error, check that your user has read and write access to the device through the `dialout` group.

## 3. Read motor state

**This step opens serial ports and requests braking on exit.** Enter `1` for the left arm, `2` for the right arm, or `3` for both. Compare the startup log entries `[CanPort1] serial ->` and `[CanPort2] serial ->` with the device paths above. Check that joint and gripper feedback updates on each selected arm. Press `Ctrl+C` to exit. Resolve any mapping mismatch or missing feedback before calibration or motion tests.

```bash
python scripts/t701_ht_read_state.py
```

## 4. Set zero positions

![T701-HT zero pose](images/base_joint.png)

Place the joints and gripper in the zero pose shown above. Enter `1` for the left arm, `2` for the right arm, or `3` for both. **Pressing Enter immediately attempts to save the current positions as zero without further confirmation.** Each arm is calibrated independently, so one may succeed even if the other fails. Check the result and live readings for each arm. Press `Ctrl+C` to exit.

```bash
python scripts/t701_ht_set_zero.py
```

## 5. Run the demos

Verify the joint zero positions, remove any payload, and clear the arms' range of motion. Start with one arm. Run the demos from the `scripts` directory and enter `1`, `2`, or `3` to select the left arm, right arm, or both.

```bash
cd scripts
```

### Gravity compensation

**Torque commands start as soon as you select an arm and its feedback passes the startup checks.** The script uses `joint_signs` to convert motor angles to URDF coordinates and model torques back to motor coordinates before applying torque limits. Verify joint and torque directions against the URDF before running on hardware.

The demo applies `G(q)` as MIT torque feedforward to make the arm easier to move by hand. The joint `Kp` and `Kd` gains and the gripper torque are zero. Support the arm when starting and stopping the demo.

```bash
python t701_ht_gravity_compensation.py
```

The demo applies the configured joint torque limits. Press `Ctrl+C` to exit and send a brake command.

For more examples, see [T701-HT and Pinocchio](README_Pinocchio.md).

## 6. VR teleoperation

Follow the [VR teleoperation guide](README_VR.md) to start USB or WiFi streaming and `scripts/t701_ht_vr_dual_cartesian_qp_control.py`. This entry controls both arms directly. Stop Verify and clear the arms' range of motion before starting it.

See the [license](LICENSE).
