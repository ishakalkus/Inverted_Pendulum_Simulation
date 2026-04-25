import numpy as np
from scipy.linalg import solve_continuous_are

class Controller:
    def compute(self, state, target_theta=0.0, dt=0.001):
        raise NotImplementedError
        
    def reset(self):
        pass

class PIDController(Controller):
    def __init__(self, kp=100.0, ki=0.0, kd=30.0, output_limit=150.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.prev_error_theta = 0.0
        self.output_limit = output_limit

    def reset(self):
        self.integral = 0.0
        self.prev_error_theta = 0.0

    def compute(self, state, target_theta=0.0, dt=0.001):
        x, dx, theta, dtheta = state
        error_theta = target_theta - theta
        error_theta = (error_theta + np.pi) % (2 * np.pi) - np.pi
        
        self.integral += error_theta * dt
        if self.output_limit > 0 and self.ki > 0:
            max_i = self.output_limit / self.ki
            self.integral = np.clip(self.integral, -max_i, max_i)
            
        derivative = (error_theta - self.prev_error_theta) / dt
        self.prev_error_theta = error_theta
        
        force = -(self.kp * error_theta + self.ki * self.integral + self.kd * derivative)
        
        # Positional alignment loosely imitating LQR
        kx = 10.0
        kdx = 15.0
        pos_correction = (kx * x + kdx * dx)
        force += pos_correction
        
        if self.output_limit > 0:
            force = np.clip(force, -self.output_limit, self.output_limit)
        return force

class LQRController(Controller):
    def __init__(self, M=1.0, m=0.1, l=1.0, g=9.81, output_limit=150.0):
        self.output_limit = output_limit
        self.M = M
        self.m = m
        self.l = l
        self.g = g
        self.K = np.zeros(4)
        self.update_gains()
        
    def update_gains(self):
        A = np.array([
            [0, 1, 0, 0],
            [0, 0, -self.m*self.g/self.M, 0],
            [0, 0, 0, 1],
            [0, 0, (self.M+self.m)*self.g/(self.M*self.l), 0]
        ])
        B = np.array([
            [0],
            [1/self.M],
            [0],
            [-1/(self.M*self.l)]
        ])
        Q = np.diag([10, 1, 100, 10]) # High penalty on angle
        R = np.array([[0.1]]) # Small penalty on effort
        try:
            P = solve_continuous_are(A, B, Q, R)
            self.K = (np.linalg.inv(R) @ B.T @ P).flatten()
        except:
            self.K = np.array([-10.0, -13.57, -96.23, -30.37])

    def compute(self, state, target_theta=0.0, dt=0.001):
        x, dx, theta, dtheta = state
        theta_wrapped = (theta + np.pi) % (2 * np.pi) - np.pi
        
        state_error = np.array([x, dx, theta_wrapped - target_theta, dtheta])
        force = -np.dot(self.K, state_error)
        
        if self.output_limit > 0:
            force = np.clip(force, -self.output_limit, self.output_limit)
        return force

class SwingUpController(Controller):
    def __init__(self, M=1.0, m=0.1, l=1.0, g=9.81, output_limit=150.0):
        self.lqr = LQRController(M, m, l, g, output_limit)
        self.m = m
        self.l = l
        self.g = g
        self.output_limit = output_limit
        self.catching = False

    def reset(self):
        self.catching = False

    def compute(self, state, target_theta=0.0, dt=0.001):
        x, dx, theta, dtheta = state
        theta_wrapped = (theta + np.pi) % (2 * np.pi) - np.pi
        
        # If it enters the strict catching region, lock onto LQR. 
        # If it falls, release.
        if abs(theta_wrapped) < 0.35:
            self.catching = True
        elif abs(theta_wrapped) > 1.5:
            self.catching = False
            
        if self.catching:
            return self.lqr.compute(state, target_theta, dt)
        
        # Energy based pumping
        E0 = self.m * self.g * self.l
        E = 0.5 * self.m * (self.l * dtheta)**2 + self.m * self.g * self.l * np.cos(theta_wrapped)
        
        k_E = 3.0
        force = k_E * (E - E0) * dtheta * np.cos(theta_wrapped)
        
        # Prevent railing out
        kx = 5.0
        kdx = 5.0
        force -= (kx * x + kdx * dx)
        
        if self.output_limit > 0:
            force = np.clip(force, -self.output_limit, self.output_limit)
        return force
