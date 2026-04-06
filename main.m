
load('data/params.mat');

t0 = 0;
tf = 10;
t_step = 0.01;
tspan = t0:t_step:tf;

y0 = [0; 0; 2.8; 0];
y_set = [0; 0; pi; 0];

% compute LQR gain
[A, B, C, D] = get_linear_params(p);
sys = ss(A, B, C, D);
Q = diag([100, 1, 1000, 1]); % penalize x with 100, angle with 1000
R = 0.01;
[K,S,P] = lqr(sys,Q,R);

% Check stability: Are all real parts of the poles negative?
is_stable = all(real(P) < 0);

% Print result to console
fprintf('\n--- Stability Analysis ---\n');
if is_stable
    fprintf('System is STABLE. Max real part: %.4f\n', max(real(P)));
else
    fprintf('System is UNSTABLE! Max real part: %.4f\n', max(real(P)));
end
    

[t, y] = ode45(@(t, y) closed_loop_dynamics(t, y, y_set, p, @controller_lqr, K), tspan, y0);

plot_results(t, y, y_set);

%animate_pendulum(t, y, p);

interactive_simulation(t, y, p);