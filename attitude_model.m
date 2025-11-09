% -- States --

syms qw qx qy qz
q = [qw; qx; qy; qz]; % Attitude Quaternion

syms w1 w2 w3
ang_vel = [w1; w2; w3]; % Angular Velocity

syms rwx rwy rwz
rw_ang_vel = [rwx; rwy; rwz]; % Reaction Wheel Angular Velocity

states = [q; ang_vel; rw_ang_vel];

% -- Input --

syms tx ty tz
torque = [tx; ty; tz];

% -- Constants --
% Moment of Inertia
MOI = [1.10 0.05 0.00; 0.05 1.90 -0.01; 0.00 -0.01 1.12];

% Reaction Wheel Inertia
rw_inertia = [1; 1; 1]*1e-3;

% Reaction Wheel Damping Factor
damping = 0.1;

% -- Dynamics Equations --
quaternion_dot = 0.5 * skew_sym_matrix(ang_vel) * q;

rw_mom = rw_inertia .* rw_ang_vel;
net_moment = torque - cross(ang_vel, MOI * ang_vel + rw_mom);
ang_vel_dot = MOI \ net_moment;


rw_ang_vel_dot = (torque - damping.*rw_ang_vel) ./ rw_inertia;

f = [quaternion_dot; ang_vel_dot; rw_ang_vel_dot];

% -- Linearized Model --

state_jacobian_matrix_A = jacobian(f, states);
input_jacobian_matrix_B = jacobian(f, torque);

state_eq = [1; 0; 0; 0; 0.01; 0.01; 0.01; 6500; 6500; 6500];
torque_eq = [0; 0; 0]*6500/damping;

A_num = double(subs(state_jacobian_matrix_A, [states; torque], [state_eq; torque_eq]));
B_num = double(subs(input_jacobian_matrix_B, [states; torque], [state_eq; torque_eq]));

% -- LQR --

Q = diag([20 20 20 20 1 1 1 1e-4 1e-4 1e-4]);
R = diag([1 1 1]*1e1);
lqr_gain_K = lqr(A_num, B_num, Q, R); % Compute the LQR gain

