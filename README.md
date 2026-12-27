# DARPA HeavyLift Drone Simulation

A Gazebo simulation of a tandem-rotor (Chinook-style) heavy-lift drone, with a Python hover and attitude controller connected to Gazebo through a small C++ bridge.

The default configuration hovers a 24.95 kg aircraft carrying a 99.71 kg payload (124.66 kg total) at 3.05 m (10 ft).

## Repository layout

| Path | Purpose |
| --- | --- |
| `demo_world.sdf` | World to launch: ground plane, physics, and the drone with IMU, payload and plugins |
| `model.sdf` | Drone model on its own. `demo_world.sdf` holds a separate copy, so edits here do not affect the world |
| `meshes/` | STL files for the airframe, hubs, blades and rotor assemblies (millimetres) |
| `hover.py` | Hover controller: altitude PID, roll and pitch PD, two-rotor mixing |
| `hover_bridge.cpp` | Gazebo Transport bridge between the simulator and `hover.py` |
| `hover_bridge` | Prebuilt Linux x86-64 binary of the bridge |

## Requirements

- Linux. The included binary was built on Ubuntu 24.04
- Gazebo Harmonic, with the `gz-transport13` and `gz-msgs10` development files
- A C++17 compiler and `pkg-config`
- Python 3 with NumPy and Matplotlib

On Ubuntu, after adding the [Gazebo package repository](https://gazebosim.org/docs/harmonic/install_ubuntu/):

```bash
sudo apt install gz-harmonic libgz-transport13-dev libgz-msgs10-dev \
  build-essential pkg-config python3-numpy python3-matplotlib
```

## Running the simulation

Start the world from the repository root:

```bash
gz sim -r demo_world.sdf
```

In a second terminal:

```bash
python3 hover.py
```

`hover.py` rebuilds the bridge when the binary is missing or older than `hover_bridge.cpp`. To force a rebuild, delete `hover_bridge`.

Press `Ctrl+C` to stop the controller. This clears the simulated thrust, so the drone will fall if it is airborne.

## How it works

1. The bridge reads the model pose and IMU data from Gazebo and passes them to `hover.py`.
2. The controller computes total thrust (altitude PID) and roll and pitch torques (PD).
3. Pitch torque is produced by splitting thrust between the front and rear rotors. Roll torque is produced by tilting both thrust vectors sideways.
4. The bridge applies the resulting force and torque to `base_link`, and commands the rotor speed, swashplate joints and blade pitch joints.

Lift is **not** computed from blade aerodynamics. The rotor motor constant in the world file is zero, and flight forces come from the wrench calculated in `hover.py`. Yaw is not controlled.

## Options

| Option | Default | Meaning |
| --- | --- | --- |
| `--altitude` | 3.05 | Target height of the model origin (m) |
| `--aircraft-mass-kg` | 24.95 | Aircraft mass without payload |
| `--payload-kg` | 99.71 | Payload mass |
| `--kp`, `--ki`, `--kd` | 150, 25, 350 | Altitude gains |
| `--roll-kp`, `--roll-kd` | 150, 300 | Roll gains |
| `--pitch-kp`, `--pitch-kd` | 100, 400 | Pitch gains |
| `--thrust-coefficient` | 0.0234 | Empirical thrust scaling |
| `--rotor-speed` | 280 | Rotor speed (rad/s) |
| `--rho` | 1.267 | Air density (kg/m³), Houston value |
| `--rate` | 200 | Controller update rate (Hz) |

Run `python3 hover.py --help` for the full list.

The mass options only change what the controller assumes. To change the simulated payload, also edit its mass and inertia in `demo_world.sdf`, then retune.

## Known limitations

- Roll and pitch have no integral term.
- There is no yaw control.
- The `wet_weight_tune` and `dry_weight_tune` values in `hover.py` are not used yet.
- The rotor disk area is hard-coded in `hover.py`.
- If you have a zombie gazebo process use pkill -9 -f "gz sim" pkill -9 -f "ruby.*gz" to get rid of it 
