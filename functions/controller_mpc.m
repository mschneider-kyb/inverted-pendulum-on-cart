function u_mpc = controller_mpc(z_current, solver, mpc_params)
    % CONTROLLER_MPC Executes the numerical optimization at each time step.
    %
    % Inputs:
    %   z_current  - Current state error [y - y_set] (4x1 vector)
    %   solver     - Pre-compiled CasADi solver object
    %   mpc_params - Struct containing N, n_states, n_controls, etc.
    %
    % Output:
    %   u_mpc      - The first optimal control action to be applied
    
    import casadi.*

    % --- 1. Dimensions ---
    N = mpc_params.N;
    nx = mpc_params.nx; % Number of states
    nu = mpc_params.nu; % Number of controls

    % --- 2. Warmstart (Persistent Variable) ---
    % We store the last solution to use it as the starting guess for the next 
    % call. This "Warmstart" helps IPOPT converge in very few iterations.
    persistent w0;
    total_vars = nx + N * (nx + nu);
    if isempty(w0)
        w0 = zeros(total_vars, 1);
    end

    % --- 3. Bounds and Constraints ---
    % Lower and upper bounds for the optimization variables (w)
    % In this academic example, we assume no constraints on states or inputs.
    lbw = -inf(total_vars, 1);
    ubw =  inf(total_vars, 1);
    
    % Control constraints (optional: e.g., max torque of the motor)

    % Equality constraints (Gaps must be zero for Multiple Shooting)
    % Initial Constraint (4) + Gap Constraints (N*4) + Terminal Constraint (4)
    % Total = (N + 1 + 1) * nx
    n_constraints = (N + 2) * nx; 
    lbg = zeros(n_constraints, 1);
    ubg = zeros(n_constraints, 1);

    % --- 4. Call the Solver ---
    % 'p' is the parameter we defined in setup_mpc (the initial error z_init).
    % 'x0' is our initial guess (Warmstart).
    sol = solver('x0', w0, ...
                 'p', z_current, ...
                 'lbx', lbw, 'ubx', ubw, ...
                 'lbg', lbg, 'ubg', ubg);

    % --- 5. Extract Results ---
    % Convert the CasADi DM matrix to a standard MATLAB array
    w_opt = full(sol.x);
    
    % Store the current solution for the next time step's Warmstart
    w0 = w_opt;

    % The control inputs 'u' are interleaved in the 'w' vector.
    % Based on our setup_mpc loop: w = [z0, u0, z1, u1, ..., zN]
    % Therefore, u0 starts at index (nx + 1).
    u_mpc = w_opt(nx + 1);
    
    % Debugging (optional): Check if the solver actually converged
    % stats = solver.stats();
    % if ~stats.success
    %     warning('MPC solver did not converge!');
    % end
end