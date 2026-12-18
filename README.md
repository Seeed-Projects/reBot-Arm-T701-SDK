# T701-HT SDK

[简体中文](README_CN.md)

Ubuntu 22.04 (x86_64) and Python 3.10. Run the commands below from the SDK root.

## 1. Set up the environment

If you don't have Conda, install Miniforge.

```bash
wget "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
bash Miniforge3-$(uname)-$(uname -m).sh
```

Follow the prompts to initialize Conda, then open a new terminal and return to the SDK root.

```bash
conda create -n t701-ht python=3.10 pip
conda activate t701-ht
python -I -m pip install ./motor_whl/hightorque_robot-1.2.0-cp310-cp310-linux_x86_64.whl
python -I -m pip install -r requirements.txt
```

Check the dependencies and URDF model. You can run this check with the arms disconnected.

```bash
python -I -c "import hightorque_robot, numpy, osqp, pinocchio, scipy, yaml; pinocchio.buildModelFromUrdf('T701-HT_URDF/urdf/T701-HT.urdf'); print('T701-HT environment check passed')"
```

The existing demos use [T701-HT.urdf](T701-HT_URDF/urdf/T701-HT.urdf). The separate [T701-HT-gripper.urdf](T701-HT_URDF/urdf/T701-HT-gripper.urdf) model has movable gripper fingers for visualization and offline modeling.

## 2. Check the connections

1. Connect the power supply.

   ![Power connection](images/power-connection.jpg)

2. Press the round power button.
3. Connect the computer to the mainboard's USB-C port with a USB data cable.

   ![Mainboard USB-C connection](images/type-c-mainboard.jpg)

The left arm uses CAN1 and the right arm uses CAN2. Set `board_serial` in the serial binding configuration to the communication board's USB serial number. At startup, the SDK uses the board's USB identity to locate the current serial port. [serial_binding.yaml](T701-HT_robot_param/serial_binding.yaml)

Check the mapping without opening the serial ports. Pass only the corresponding YAML file to check one arm.

```bash
ls -l /dev/serial/by-id/
python scripts/t701_ht_can_serial_adapter.py T701-HT_robot_param/T701-HT_left.yaml T701-HT_robot_param/T701-HT_right.yaml
```

If Ubuntu reports a serial port permission error, check that your user has read and write access to the device through the `dialout` group.

## 3. Read motor state

Enter `1` for the left arm, `2` for the right arm, or `3` for both. About twice a second, the script prints each joint's position, velocity, and torque, plus the gripper's position and velocity. Press `Ctrl+C` to exit.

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

**Torque commands start as soon as you select an arm and its feedback passes the startup checks.** The script uses measured joint angles directly without applying `joint_signs`. Verify joint and torque directions against the URDF before running on hardware.

The demo applies `G(q)` as MIT torque feedforward to make the arm easier to move by hand. The joint `Kp` and `Kd` gains and the gripper torque are zero. Support the arm when starting and stopping the demo.

```bash
python t701_ht_gravity_compensation.py
```

The demo applies the configured joint torque limits. Press `Ctrl+C` to exit and send a brake command.

For more examples, see [T701-HT and Pinocchio](README_Pinocchio.md).

## 6. VR teleoperation

Follow the [VR teleoperation guide](README_VR.md) to start USB or WiFi streaming and `scripts/t701_ht_vr_dual_cartesian_qp_control.py`. This entry controls both arms directly. Stop Verify and clear the arms' range of motion before starting it.

See the [license](LICENSE).
