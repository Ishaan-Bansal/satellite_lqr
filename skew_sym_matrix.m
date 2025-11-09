function [omega_mat] = skew_sym_matrix(angular_velocity)
%skew_sym_matrix: Convert angular velocity vector to skew symmetric Matrix
%   Detailed explanation goes here
arguments (Input)
    angular_velocity
end

arguments (Output)
    omega_mat
end

w1 = angular_velocity(1);
w2 = angular_velocity(2);
w3 = angular_velocity(3);

omega_mat = [0 -w1 -w2 -w3;
        w1, 0 w3 -w2;
        w2 -w3 0 w1;
        w3 w2 -w1 0];

end