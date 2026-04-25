import numpy as np

class PhysicsEngine:
    def __init__(self, M=1.0, m=0.1, l=1.0, g=9.81, dt=0.001, rail_length=10.0):
        self.M = M
        self.m = m
        self.l = l
        self.g = g
        self.dt = dt
        self.rail_length = rail_length
        
        # State: [x, dx, theta, dtheta]
        # theta = 0 means pendulum is pointing strictly UP
        self.state = np.array([0.0, 0.0, 0.1, 0.0])
        
    def reset(self):
        self.state = np.array([0.0, 0.0, 0.1, 0.0])

    def get_derivatives(self, state, force):
        x, dx, theta, dtheta = state
        
        # Apply Wall Penalty Force if cart hits rail ends
        limit = self.rail_length / 2.0
        k_wall = 10000.0  # Spring stiffness
        d_wall = 200.0    # Damping
        
        wall_force = 0.0
        if x > limit:
            wall_force = -k_wall * (x - limit) - d_wall * dx
        elif x < -limit:
            wall_force = -k_wall * (x + limit) - d_wall * dx
            
        total_force = force + wall_force
        
        sin_t = np.sin(theta)
        cos_t = np.cos(theta)
        
        total_M = self.M + self.m
        denom = self.M + self.m * sin_t**2
        
        # Accel of cart
        ddx = (total_force + self.m * sin_t * (self.l * dtheta**2 - self.g * cos_t)) / denom
        
        # Accel of pole
        ddtheta = (total_M * self.g * sin_t - total_force * cos_t - self.m * self.l * dtheta**2 * sin_t * cos_t) / (self.l * denom)
        
        return np.array([dx, ddx, dtheta, ddtheta])
        
    def step(self, force):
        """RK4 Integration"""
        k1 = self.get_derivatives(self.state, force)
        k2 = self.get_derivatives(self.state + 0.5 * self.dt * k1, force)
        k3 = self.get_derivatives(self.state + 0.5 * self.dt * k2, force)
        k4 = self.get_derivatives(self.state + self.dt * k3, force)
        
        self.state = self.state + (self.dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
