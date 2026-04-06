function [A, B, C, D] = get_linear_params(p)
% GET_LINEAR_PARAMS Linearizes the inverted pendulum dynamics around the
% upright equilibrium point (theta = pi).
%
% Inputs:
%   p - Struct containing physical parameters (M, m, L, g, d, b)
%
% Outputs:
%   A, B, C, D - State-space matrices for the system dx/dt = Ax + Bu

    % Common denominator term for linearization at theta = pi
    % At the upright position, the effective inertia is dominated by M
    det = p.M * p.L;

    % Matrix A: System Dynamics Matrix (4x4)
    % States: [x, x_dot, phi, phi_dot] where phi = theta - pi
    A = [0,      1,              0,           0;
         0, -p.d/p.M,     -p.m*p.g/p.M,  -p.b/(p.M*p.L);
         0,      0,              0,           1;
         0, p.d/(p.M*p.L), (p.M+p.m)*p.g/det, -(p.M+p.m)*p.b/(p.m*det)];

    % Matrix B: Input Matrix (4x1)
    % Input: Force u applied to the cart
    B = [0;
         1/p.M;
         0;
         1/(p.M*p.L)];

    % Matrix C: Output Matrix (4x4)
    % Assuming all states are measurable (Full State Feedback)
    C = eye(4);

    % Matrix D: Feedforward Matrix (4x1)
    D = zeros(4, 1);
end