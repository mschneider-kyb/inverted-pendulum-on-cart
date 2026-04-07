function [F, solver] = setup_mpc(p, ctrl_params)
    % SETUP_MPC Pre-compiles the CasADi optimization problem for MPC.
    %
    % This function defines the system dynamics and objective function,
    % discretizes them using a 4th-order Runge-Kutta (RK4) integrator, 
    % and encapsulates them into a reusable CasADi Function.
    %
    % Inputs:
    %   p           - Struct containing physical model parameters.
    %   ctrl_params - Struct containing MPC settings (dt, N, Q, R, etc.).
    %
    % Outputs:
    %   F           - CasADi Function: (z0, u) -> (zf, lf)
    %   solver      - Placeholder for the NLP solver object.

    import casadi.*
    
    % --- 1. Parameter Extraction & Symbol Definition ---
    y_ref   = ctrl_params.y_ref;    % Reference (e.g. [0; 0; pi; 0])
    dt      = ctrl_params.dt_mpc;   % Sampling time of one MPC interval
    M       = ctrl_params.M;        % RK4 intermediate steps per interval (for precision)
    N       = ctrl_params.N;        % Number of steps
    DT      = dt/M;                 % Time step for a single RK4 sub-step
    
    % Define symbolic variables for the state (Error-Space) and control
    z       = MX.sym('z', 4);       % [dx; dx_dot; dtheta; dtheta_dot]
    u       = MX.sym('u');          % Control input (Scalar)
    
    % Weighting matrices for the quadratic cost
    Q_mat   = ctrl_params.Q;
    R_mat   = ctrl_params.R;
    
    % --- 2. Continuous-Time Dynamics & Stage Cost ---
    % z_dot defines the system of differential equations (ODE)
    z_dot   = nonlinear_model(z + y_ref, u, p); 
    
    % l defines the "Lagrange term" or stage cost rate: z'Qz + u'Ru
    l       = z' * Q_mat * z + u' * R_mat * u;
    
    % Create a continuous-time symbolic function f: (z, u) -> (z_dot, l)
    f = Function('f', {z, u}, {z_dot, l});
    
    % --- 3. Discretization using RK4 (Integration over Interval dt) ---
    Z0      = MX.sym('Z0', 4);      % Initial state at the start of the interval
    U       = MX.sym('U');          % Control input (constant over the interval)
    
    % Initialize integration variables
    Z       = Z0;
    l_sum   = 0;
    
    % Perform M RK4 steps to integrate the ODE over the total duration dt
    for j = 1:M
        [k1, k1_q] = f(Z, U);
        [k2, k2_q] = f(Z + DT/2 * k1, U);
        [k3, k3_q] = f(Z + DT/2 * k2, U);
        [k4, k4_q] = f(Z + DT * k3, U);
        
        % Update state using the weighted average of slopes
        Z     = Z     + DT/6 * (k1 + 2*k2 + 2*k3 + k4);
        % Integrate the cost concurrently
        l_sum = l_sum + DT/6 * (k1_q + 2*k2_q + 2*k3_q + k4_q);
    end
    
    % --- 4. Final Discrete-Time Function Creation ---
    % F represents the mapping from the current state/control to the next state
    % and the accumulated cost over that specific time interval.
    F = Function('F', {Z0, U}, {Z, l_sum}, ...
                 {'z0', 'u'}, {'zf', 'lf'});

    % --- 5. NLP Solver Construction ---
    n_states = ctrl_params.nx;
    n_controls = ctrl_params.nu;
    
    % Pre-allocate numerical vectors (Used later in the simulation loop)
    total_vars = n_states + N * (n_states + n_controls);
    lbw = -inf(total_vars, 1);
    ubw =  inf(total_vars, 1);
    w0  =  zeros(total_vars, 1);
    
    % Bounds for constraints (Gaps must be exactly 0)
    lbg = zeros(N * n_states, 1);
    ubg = zeros(N * n_states, 1);
    
    % This is the parameter for the current measurement
    z_init = MX.sym('z_init', 4); 
    
    w = {};  % Collection of optimization variables (MX)
    g = {};  % Collection of constraints (MX)
    J = 0;   % Scalar objective function (MX)
    
    % 1. Lift initial state
    zk = MX.sym('z_0', 4);
    w{end+1} = zk;
    % This constraint forces the first variable to match the parameter z_init
    g{end+1} = zk - z_init; 
    
    for k = 0:N-1
        % 2. Add control variable for interval k
        uk = MX.sym(['u_' num2str(k)]);
        w{end+1} = uk;
        
        % 3. Call the discrete template F
        % Inputs: current state zk, control uk
        % Outputs: predicted next state zk_end, interval cost l_k
        [zk_end, l_k] = F(zk, uk);
        J = J + l_k;
        
        % 4. Add state variable for the NEXT node (k+1)
        zk = MX.sym(['z_' num2str(k+1)], 4); 
        w{end+1} = zk;
        
        % 5. Continuity constraint (Gap closing)
        % Prediction from F must match the next optimization variable zk
        g{end+1} = zk_end - zk; 
    end

    % --- Terminal Equality Constraint (TEC) ---
    % After the loop, 'zk' is exactly the symbol for z_N.
    % We force it to be zero (or your target equilibrium).
    g{end+1} = zk; 
    
    % Update lbg/ubg for the solver
    % Since g now has one extra entry (z_N), we must add 4 zeros to the bounds.
    lbg = [zeros(N * n_states, 1); zeros(n_states, 1)];
    ubg = [zeros(N * n_states, 1); zeros(n_states, 1)];

    % --- 6. Problem Definition & Solver Creation ---
    % 'p' (parameters) must be included so the solver knows z_init is an input.
    prob = struct('f', J, 'x', vertcat(w{:}), 'g', vertcat(g{:}), 'p', z_init);
    
    % Define solver options (optional but recommended for MPC)
    opts = struct;
    opts.ipopt.print_level = 0; % Keep it quiet during simulation
    opts.ipopt.tol = 1e-6;
    
    % Compile the solver ONCE
    solver = nlpsol('solver', 'ipopt', prob, opts);
end