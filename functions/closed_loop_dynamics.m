function dy = closed_loop_dynamics(t, y, y_set, p, ctrl_handle, ctrl_params)
% CLOSED_LOOP_DYNAMICS Simulates the interaction between a controller and the plant.
% This function acts as a wrapper for ODE solvers to evaluate the state
% derivatives of a controlled system at each time step.

    % 1. Compute control input 'u' based on the current state 'y' and setpoint 'y_set'
    % The 'ctrl_handle' abstracts the specific algorithm (PID, LQR, or MPC).
    u = ctrl_handle(y, y_set, ctrl_params);

    % 2. Evaluate the system's differential equations (the 'plant')
    % The 'model_handle' points to the nonlinear dynamics to represent
    % the real-world behavior of the system.
    dy = nonlinear_model(t, y, u, p);
    
end

