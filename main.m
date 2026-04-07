addpath("casadi-3.7.2-osx64-matlab2018b/")
load('data/params.mat');

t0 = 0;
tf = 10;
dt = 0.01;
tspan = t0:dt:tf;

y0 = [0; 0; 2.8; 0];
y_set = [0; 0; pi; 0];

%% LQR control
[A, B, C, D] = get_linear_params(p);
sys = ss(A, B, C, D);
Q = diag([100, 1, 1000, 1]); % penalize x with 100, angle with 1000
R = 0.01;
[K,S,P] = lqr(sys,Q,R);

[t_lqr, y_lqr] = ode45(@(t, y) closed_loop_dynamics(y, y_set, p, @controller_lqr, K), tspan, y0);

interactive_simulation(t_lqr, y_lqr, p);
plot_results(t_lqr, y_lqr, y_set);

%% PD control
pid_params.Kp_pos = -0.2;      % Move cart: negative because tilt left -> move right
pid_params.Kd_pos = -0.11;
pid_params.Kp_angle = 800.0;   % Stabilize pendulum: high gain for fast reaction
pid_params.Kd_angle = 50.0;

% --- Simulation ---
% Wrap the call to pass the pid_params struct as the 'K' argument
[t_pd, y_pd] = ode45(@(t, y) closed_loop_dynamics(y, y_set, p, ...
                @controller_cascade_pd, pid_params), tspan, y0);

%animate_pendulum(t, y, p);
plot_results(t_pd, y_pd, y_set);
interactive_simulation(t_pd, y_pd, p);

%% MPC control
mpc_params.dt_mpc   = 0.01;                 % Sampling time (sampling interval)
mpc_params.N        = 20;                   % Prediction Horizon (e.g., looks 0.2s into the future)
mpc_params.nx       = size(y_set, 1);       % Number of states
mpc_params.nu       = 1;                    % Number of inputs
mpc_params.y_ref    = y_set;                % Equilibrium/Target state [x; x_dot; theta; theta_dot]
mpc_params.M        = 4;                    % RK4 intermediate steps for internal integration
mpc_params.Q        = diag([100, 1, 1000, 1]); % State weighting matrix
mpc_params.R        = 0.01;                 % Control weighting (scalar)

% 1. Pre-compile the Optimal Control Problem (OCP)
% This creates the symbolic 'solver' object once before the loop starts.
[~, solver] = setup_mpc(p, mpc_params);

% Simulation timing
t_mpc = t0:mpc_params.dt_mpc:tf;            % Time vector for the simulation

% Initialization
y_current = y0;                             % Start state in physical coordinates
results_y = [];                             % Buffer for state trajectory
results_u = [];                             % Buffer for control inputs

% --- Main Simulation Loop (Receding Horizon) ---
for i = 1:length(t_mpc)-1
    % 2. Transform physical state to error coordinates
    % The MPC is designed to drive the error 'z' to zero.
    z_current = y_current - mpc_params.y_ref;
    
    % 3. Call MPC Controller
    % Solves the OCP starting from z_current and returns the first optimal control action.
    % Note: You must pass z_current to the solver as the parameter 'p'.
    u_mpc = controller_mpc(z_current, solver, mpc_params);
    
    % 4. Simulate System Physics (Plant)
    % We apply u_mpc as a constant input over the interval [t_i, t_i+1] (Zero-Order Hold).
    t_start = t_mpc(i);
    t_end   = t_mpc(i+1);
    
    % Use ode45 for high-precision simulation of the nonlinear plant
    [t_ode, y_ode] = ode45(@(t, y) nonlinear_model(y, u_mpc, p), [t_start, t_end], y_current);
    
    % 5. Update for the next iteration
    y_current = y_ode(end, :)';             % Final state of integration becomes new initial state
    
    % 6. Data Logging
    % Store y (excluding the last point to avoid duplicates at interval boundaries)
    results_y = [results_y; y_current'];
    % Store the control input applied during this interval
    results_u = [results_u; u_mpc];
end

% Final data point addition
results_y = [results_y; y_current'];

plot_results(t_mpc', results_y, y_set);
interactive_simulation(t_mpc', results_y, p);

%% plot all together

% Collect all data
results_all.lqr.t = t_lqr; results_all.lqr.y = y_lqr;
results_all.pd.t  = t_pd;  results_all.pd.y  = y_pd;
results_all.mpc.t = t_mpc'; results_all.mpc.y = results_y;

% Call the wrapper
plot_comparison_wrapper(results_all, y_set);