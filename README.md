The aim of this project was to design control and plant dynamics model of satellite for attitude determination. 

# Plant Model Design
The state of the system consists of the quaternion (attitude), angular velocity and the angular momentum of the reaction wheels. The input to the system consists of the applied torques to the three reaction wheels. The plant was designed through the use of the following equations:
Rigid Body Equation: $I\dot{\omega} + \omega \times (I\omega + h_r \omega) = \tau$
Quaternion Dynamics: $\dot{q} = \frac{1}{2} \Omega(\omega)q$

# Control Law Design
The control system consists of an Integral Action Linear Quadratic Regulator (LQR). The linearized model follows design of the plant model as described above. An integral term was added to account for the disturbance torque inherent to the plant model. 
The tuning procedure for this controller was minimal since the optimal gain is calculated through solving the Ricatti equation. However, the cost matrices had to be tuned and finalized to be:
```
Q = diag([20 20 20 20 1 1 1 1e-4 1e-4 1e-4]);
R = diag([1 1 1]*1e1);
```

The procedure can be broken down into three decisions. Firstly, assign a cost of $10^{-4}$ to bring the angular moment of the same order of magnitude as the other states. Secondly, increase the cost on the quaternion to improve attitude convergence. Lastly, increase the cost on the torque to limit a large input.

# Results
The controller demonstrates a satisfactory preliminary performance through minimal overshoot, minimal control effort ($\lt1Nms$) and minimal settling time ($\lt10s$). The convergence of the angular velocity and reaction wheel angular momentum meets expectations. However, the attitude convergence remains subpar in the z-axis due a large offset in the initial and final z-attitude. This can be resolved in future work through a gradual change in desired attitude. 

# Future Work
The next steps to improve this model would be to as follows. Implement a clamped ramping function to gradually change desired state. Implement saturation limits to the commanded torque to mimic real life behaviour of reaction wheels.

