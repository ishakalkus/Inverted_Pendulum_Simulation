import numpy as np
from physics import PhysicsEngine
from controller import PIDController, LQRController, SwingUpController

class SimulationManager:
    def __init__(self, physics_dt=0.001):
        # Increased limit for Swing-Up phase
        self.physics = PhysicsEngine(dt=physics_dt, rail_length=15.0)
        
        self.controllers = {
            "PID": PIDController(kp=100.0, ki=0.0, kd=30.0, output_limit=200.0),
            "LQR": LQRController(M=self.physics.M, m=self.physics.m, l=self.physics.l, g=self.physics.g, output_limit=200.0),
            "Swing-Up": SwingUpController(M=self.physics.M, m=self.physics.m, l=self.physics.l, g=self.physics.g, output_limit=200.0)
        }
        self.current_ctrl_name = "PID"
        
        self.running = False
        self.current_time = 0.0
        
        self.max_history = 1000
        self.hist_time = np.zeros(self.max_history)
        self.hist_theta = np.zeros(self.max_history)
        self.hist_force = np.zeros(self.max_history)
        self.hist_idx = 0
        self.hist_full = False
        
        self.manual_force = 0.0
        self.disturbance_mag = 200.0

    def set_controller(self, name):
        if name in self.controllers:
            self.current_ctrl_name = name
            self.controllers[name].reset()

    def reset(self):
        self.physics.reset()
        for ctrl in self.controllers.values():
            ctrl.reset()
        self.current_time = 0.0
        self.hist_idx = 0
        self.hist_full = False
        self.hist_time.fill(0)
        self.hist_theta.fill(0)
        self.hist_force.fill(0)
        self.manual_force = 0.0
        
    def step_simulation(self, batch_steps=10):
        if not self.running:
            return

        ctrl = self.controllers[self.current_ctrl_name]

        for _ in range(batch_steps):
            force = ctrl.compute(self.physics.state, target_theta=0.0, dt=self.physics.dt)
            total_force = force + self.manual_force
            self.manual_force *= 0.8
            self.physics.step(total_force)
            self.current_time += self.physics.dt
            
        self.hist_time[self.hist_idx] = self.current_time
        self.hist_theta[self.hist_idx] = self.physics.state[2]
        self.hist_force[self.hist_idx] = total_force
        
        self.hist_idx += 1
        if self.hist_idx >= self.max_history:
            self.hist_idx = 0
            self.hist_full = True

    def apply_impulse(self):
        self.manual_force += self.disturbance_mag
        
    def get_history(self):
        if self.hist_full:
            t = np.concatenate((self.hist_time[self.hist_idx:], self.hist_time[:self.hist_idx]))
            th = np.concatenate((self.hist_theta[self.hist_idx:], self.hist_theta[:self.hist_idx]))
            f = np.concatenate((self.hist_force[self.hist_idx:], self.hist_force[:self.hist_idx]))
            return t, th, f
        else:
            return (self.hist_time[:self.hist_idx], 
                    self.hist_theta[:self.hist_idx], 
                    self.hist_force[:self.hist_idx])
