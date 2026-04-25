import sys
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PyQt6.QtWidgets import (QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, 
                             QPushButton, QSlider, QLabel, QGridLayout, QComboBox)
from PyQt6.QtCore import Qt, QTimer

from simulation import SimulationManager

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Real-Time Cart-Pole Simulation")
        self.resize(1300, 850)
        
        self.sim = SimulationManager(physics_dt=0.001)
        self.timer_interval_ms = 16
        self.steps_per_frame = 16 

        self._init_ui()
        
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_simulation)
        self.update_visualization()
        
    def _init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)
        
        # Left Panel: 3D
        self.gl_view = gl.GLViewWidget()
        self.gl_view.opts['distance'] = 22
        self.gl_view.opts['elevation'] = 15
        self.gl_view.opts['azimuth'] = 50
        main_layout.addWidget(self.gl_view, stretch=2)
        
        self._init_3d_scene()
        
        # Right Panel: Controls
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        main_layout.addWidget(right_panel, stretch=1)
        
        # Plots
        self.plot_theta = pg.PlotWidget(title="Pendulum Angle (rad)")
        self.plot_theta.setYRange(-np.pi, np.pi)
        self.plot_theta.showGrid(x=True, y=True, alpha=0.3)
        self.curve_theta = self.plot_theta.plot(pen=pg.mkPen('y', width=2))
        right_layout.addWidget(self.plot_theta)
        
        self.plot_force = pg.PlotWidget(title="Control Force (N)")
        self.plot_force.setYRange(-300, 300)
        self.plot_force.showGrid(x=True, y=True, alpha=0.3)
        self.curve_force = self.plot_force.plot(pen=pg.mkPen('c', width=2))
        right_layout.addWidget(self.plot_force)
        
        # Dashboard
        controls_layout = QGridLayout()
        right_layout.addLayout(controls_layout)
        
        # Controller Selector
        controls_layout.addWidget(QLabel("Controller Mode:"), 0, 0)
        self.combo_ctrl = QComboBox()
        self.combo_ctrl.addItems(["PID", "LQR", "Swing-Up"])
        self.combo_ctrl.currentTextChanged.connect(self.change_controller)
        controls_layout.addWidget(self.combo_ctrl, 0, 1, 1, 2)
        
        # PID Sliders
        self.slider_kp = QSlider(Qt.Orientation.Horizontal)
        self.slider_kp.setRange(0, 500)
        self.slider_kp.setValue(100)
        controls_layout.addWidget(QLabel("Kp:"), 1, 0)
        controls_layout.addWidget(self.slider_kp, 1, 1)
        self.lbl_kp = QLabel("100")
        controls_layout.addWidget(self.lbl_kp, 1, 2)
        self.slider_kp.valueChanged.connect(self.update_pid_params)
        
        self.slider_kd = QSlider(Qt.Orientation.Horizontal)
        self.slider_kd.setRange(0, 200)
        self.slider_kd.setValue(30)
        controls_layout.addWidget(QLabel("Kd:"), 2, 0)
        controls_layout.addWidget(self.slider_kd, 2, 1)
        self.lbl_kd = QLabel("30")
        controls_layout.addWidget(self.lbl_kd, 2, 2)
        self.slider_kd.valueChanged.connect(self.update_pid_params)

        # Disturbance
        self.slider_dist = QSlider(Qt.Orientation.Horizontal)
        self.slider_dist.setRange(0, 1000)
        self.slider_dist.setValue(int(self.sim.disturbance_mag))
        controls_layout.addWidget(QLabel("Disturb. Mag:"), 3, 0)
        controls_layout.addWidget(self.slider_dist, 3, 1)
        self.lbl_dist = QLabel(str(self.sim.disturbance_mag))
        controls_layout.addWidget(self.lbl_dist, 3, 2)
        self.slider_dist.valueChanged.connect(self.update_disturbance)
        
        # Buttons
        btn_layout = QHBoxLayout()
        right_layout.addLayout(btn_layout)
        
        self.btn_start = QPushButton("Start Simulation")
        self.btn_start.clicked.connect(self.toggle_simulation)
        btn_layout.addWidget(self.btn_start)
        
        self.btn_reset = QPushButton("Reset State")
        self.btn_reset.clicked.connect(self.reset_simulation)
        btn_layout.addWidget(self.btn_reset)
        
        self.btn_impulse = QPushButton("Apply Disturbance")
        self.btn_impulse.clicked.connect(self.sim.apply_impulse)
        btn_layout.addWidget(self.btn_impulse)

    def change_controller(self, text):
        self.sim.set_controller(text)
        
    def update_disturbance(self, val):
        self.sim.disturbance_mag = float(val)
        self.lbl_dist.setText(str(val))

    def update_pid_params(self):
        kp = float(self.slider_kp.value())
        kd = float(self.slider_kd.value())
        if "PID" in self.sim.controllers:
            self.sim.controllers["PID"].kp = kp
            self.sim.controllers["PID"].kd = kd
        self.lbl_kp.setText(str(kp))
        self.lbl_kd.setText(str(kd))

    def _init_3d_scene(self):
        self.grid = gl.GLGridItem()
        self.grid.setSize(20, 20)
        self.gl_view.addItem(self.grid)
        
        # Rail visuals
        r_l = self.sim.physics.rail_length
        m_h = 0.5  # height above grid
        rail_verts = np.array([
            [-r_l/2, -0.2, m_h-0.2], [r_l/2, -0.2, m_h-0.2], [r_l/2, 0.2, m_h-0.2], [-r_l/2, 0.2, m_h-0.2],
            [-r_l/2, -0.2, m_h], [r_l/2, -0.2, m_h], [r_l/2, 0.2, m_h], [-r_l/2, 0.2, m_h]
        ])
        faces = np.array([
            [0,1,2],[0,2,3],[0,1,5],[0,5,4],[1,2,6],[1,6,5],
            [2,3,7],[2,7,6],[3,0,4],[3,4,7],[4,5,6],[4,6,7]
        ])
        self.rail_mesh = gl.GLMeshItem(vertexes=rail_verts, faces=faces, color=(0.5, 0.5, 0.5, 1.0), drawEdges=True, edgeColor=(0.2,0.2,0.2,1))
        self.gl_view.addItem(self.rail_mesh)

        # Motor Block (Box at one end)
        motor_verts = np.array([
            [-r_l/2-1.0, -0.5, m_h-0.5], [-r_l/2, -0.5, m_h-0.5], [-r_l/2, 0.5, m_h-0.5], [-r_l/2-1.0, 0.5, m_h-0.5],
            [-r_l/2-1.0, -0.5, m_h+0.5], [-r_l/2, -0.5, m_h+0.5], [-r_l/2, 0.5, m_h+0.5], [-r_l/2-1.0, 0.5, m_h+0.5]
        ])
        self.motor_mesh = gl.GLMeshItem(vertexes=motor_verts, faces=faces, color=(0.9, 0.4, 0.2, 1.0))
        self.gl_view.addItem(self.motor_mesh)

        # Pulley Block (Smaller box at other end)
        pulley_verts = np.array([
            [r_l/2, -0.3, m_h-0.3], [r_l/2+0.6, -0.3, m_h-0.3], [r_l/2+0.6, 0.3, m_h-0.3], [r_l/2, 0.3, m_h-0.3],
            [r_l/2, -0.3, m_h+0.3], [r_l/2+0.6, -0.3, m_h+0.3], [r_l/2+0.6, 0.3, m_h+0.3], [r_l/2, 0.3, m_h+0.3]
        ])
        self.pulley_mesh = gl.GLMeshItem(vertexes=pulley_verts, faces=faces, color=(0.3, 0.6, 0.9, 1.0))
        self.gl_view.addItem(self.pulley_mesh)

        # Cart
        c_verts = np.array([
            [-0.6, -0.5, m_h], [0.6, -0.5, m_h], [0.6, 0.5, m_h], [-0.6, 0.5, m_h],
            [-0.6, -0.5, m_h+1.0], [0.6, -0.5, m_h+1.0], [0.6, 0.5, m_h+1.0], [-0.6, 0.5, m_h+1.0]
        ])
        self.cart_mesh = gl.GLMeshItem(vertexes=c_verts, faces=faces, color=(0.2, 0.7, 0.4, 1.0), drawEdges=True, edgeColor=(1,1,1,1))
        self.gl_view.addItem(self.cart_mesh)

        # Belts
        self.belt_top = gl.GLLinePlotItem(color=(0.1, 0.1, 0.1, 1), width=4)
        self.belt_bot = gl.GLLinePlotItem(color=(0.1, 0.1, 0.1, 1), width=4)
        self.gl_view.addItem(self.belt_top)
        self.gl_view.addItem(self.belt_bot)

        # Pendulum
        self.rod_line = gl.GLLinePlotItem(pos=np.array([[0,0,0], [0,0,2]]), color=(0.9, 0.9, 0.9, 1.0), width=6, antialias=True)
        self.gl_view.addItem(self.rod_line)
        
        md_sphere = gl.MeshData.sphere(rows=15, cols=20)
        self.mass_mesh = gl.GLMeshItem(meshdata=md_sphere, color=(0.8, 0.3, 0.3, 1.0), smooth=True)
        self.gl_view.addItem(self.mass_mesh)

    def toggle_simulation(self):
        self.sim.running = not self.sim.running
        if self.sim.running:
            self.btn_start.setText("Pause Simulation")
            self.timer.start(self.timer_interval_ms)
        else:
            self.btn_start.setText("Resume Simulation")
            self.timer.stop()

    def reset_simulation(self):
        self.sim.reset()
        if self.sim.current_ctrl_name == "Swing-Up":
            self.sim.physics.state[2] = np.pi  # Set completely downwards
        self.update_visualization()
        self.update_plots()
        
    def update_simulation(self):
        self.sim.step_simulation(batch_steps=self.steps_per_frame)
        self.update_visualization()
        self.update_plots()
        
    def update_visualization(self):
        x, dx, theta, dtheta = self.sim.physics.state
        visual_l = self.sim.physics.l * 3.0 
        
        # Constraints max rendering if it clips slightly
        r_l = self.sim.physics.rail_length
        m_h = 0.5
        c_h = m_h + 1.0 # top of cart box
        
        self.cart_mesh.resetTransform()
        self.cart_mesh.translate(x, 0, 0)
        
        # Belt updates
        # Top belt connected between cart and pulley/motor
        b_z = m_h + 0.3
        self.belt_top.setData(pos=np.array([
            [-r_l/2 - 0.2, 0, b_z], 
            [x, 0, b_z], 
            [r_l/2 + 0.2, 0, b_z]
        ]))
        # Bottom belt return underneath the rail
        self.belt_bot.setData(pos=np.array([
            [-r_l/2 - 0.2, 0, m_h - 0.4], 
            [r_l/2 + 0.2, 0, m_h - 0.4]
        ]))
        
        end_x = x + visual_l * np.sin(theta)
        end_z = c_h + visual_l * np.cos(theta)
        self.rod_line.setData(pos=np.array([[x, 0, c_h], [end_x, 0, end_z]]))
        
        self.mass_mesh.resetTransform()
        self.mass_mesh.scale(0.4, 0.4, 0.4)
        self.mass_mesh.translate(end_x, 0, end_z)
        
    def update_plots(self):
        t, th, f = self.sim.get_history()
        if len(t) > 0:
            self.curve_theta.setData(t, th)
            self.curve_force.setData(t, f)
            self.plot_theta.setXRange(t[0], t[-1] if t[-1] > t[0] else t[0] + 1)
            self.plot_force.setXRange(t[0], t[-1] if t[-1] > t[0] else t[0] + 1)
