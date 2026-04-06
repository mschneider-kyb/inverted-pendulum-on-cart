function u = controller_cascade_pdd(y, y_set, ctrl_params)
    % CONTROLLER_CASCADE_PD Implements a dual-loop control strategy.
    % y: Current state [x; x_dot; theta; theta_dot]
    % y_set: Desired state [x_set; 0; pi; 0]
    % ctrl_params: Struct containing gains (Kp_pos, Kd_pos, Kp_angle, Kd_angle)

    % --- OUTER LOOP: Position Control ---
    % Goal: Calculate a tilt angle (theta_cmd) to move the cart to x_set
    error_x = y_set(1) - y(1);      % Error in meters
    error_x_dot = y_set(2) - y(2);  % Error in m/s
    
    % PD-Logic for position: Output is the "commanded tilt"
    % Note: A positive position error requires a negative tilt to accelerate right
    theta_cmd = ctrl_params.Kp_pos * error_x + ctrl_params.Kd_pos * error_x_dot;
    
    % Safety: Limit the commanded angle to +/- 15 degrees to stay in linear range
    max_tilt = deg2rad(15);
    theta_cmd = max(min(theta_cmd, max_tilt), -max_tilt);

    % --- INNER LOOP: Angle Control ---
    % Goal: Stabilize the pendulum around the dynamic setpoint (pi + theta_cmd)
    target_theta = pi + theta_cmd;
    error_theta = target_theta - y(3);
    
    % Critical: Normalize the angle error to [-pi, pi] to prevent "winding"
    error_theta = atan2(sin(error_theta), cos(error_theta));
    
    % D-term for angle: Using measured angular velocity y(4)
    % Since target angular velocity is 0, error_dot is simply (0 - y(4))
    error_theta_dot = 0 - y(4);
    
    % Final PD-Logic for the motor force u
    u = ctrl_params.Kp_angle * error_theta + ctrl_params.Kd_angle * error_theta_dot;
end