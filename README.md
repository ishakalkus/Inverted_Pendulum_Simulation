# Real-Time Cart-Pole Simulation

![Simulation Screenshot](./sim_screenshot.png)

A high-fidelity, real-time interactive inverted pendulum (cart-pole) simulation built completely in Python. Designed for control-systems experimentation, it pairs purely mathematical non-linear physics limits against hardware-accelerated 3D graphics in a single native desktop interface.

## 🚀 Features

* **Sub-Millisecond Physics Core**: Uses a custom 4th-Order Runge-Kutta numerical solver mapping complete non-linear equations of motion. It includes a stiff-spring penalty method bounding the cart strictly to physical rail constraints resulting in highly realistic bounce impulses when crashing.
* **Modern Swappable Controllers**:
  * **LQR**: Full-state feedback controller with perfectly isolated optimal gains.
  * **PID**: Heuristically clamped Proportional-Integral-Derivative tracker.
  * **Energy Swing-Up**: Custom control logic that actively tracks Total Kinetic/Potential Energy to pump the pendulum from bottom-dead-center to resonance, handing it off securely to the LQR loop for catching.
* **3D PyQt6 Graphics**: Avoids slow web technologies. Built directly onto native Qt instances mapping `pyqtgraph.opengl` meshes perfectly to UI tuning parameters and polling realtime matplotlib-like streaming plots.
* **Driven Rail Environment**: Visually includes translating 3D cart tracks alongside moving synchronization belts attached to physical geometries (Motor / Pulley bindings).

## 🛠️ Usage

### Prerequisites
Make sure you have a modern Python 3.10+ version running, then install the dependencies out of the box:
```bash
pip install -r requirements.txt
```

### Launching the Simulator
Fire up the main entry-point:
```bash
python main.py
```

### Controls
1. Select the **Controller Mode** via the dropdown (PID, LQR, or Swing-up).
2. Tune individual gains live dynamically to explore instability.
3. Slide the **Disturb. Mag** scale and click `Apply Disturbance` to kick the cart and verify convergence.
4. Hit `Reset State` when the pendulum drops beyond recovery limits.

## 🧠 System Architecture

- `main.py`: `QApplication` orchestration loop.
- `physics.py`: Completely detached rigid-body integration calculations managing limits and states `[x, dx, theta, dtheta]`.
- `controller.py`: Swappable algorithmic architectures abstracting the mathematical recovery logics.
- `simulation.py`: Dispatches multiple rapid mathematical precision ticks prior to releasing data chunks cleanly to the rendering buffers aiming at maintaining 60 FPS.
- `visualization.py`: Handles all mesh definitions, slider interrupts, and data plotting pipelines.
