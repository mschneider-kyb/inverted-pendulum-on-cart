function u = controller_cascade_pid(y, y_set, ctrl_params)
    error_x = y(1) - y_set(1);
    error_dot_x = y(2) - y_set(2);
    theta_cmd = ctrl_params.p_gain_pos * error_x + ctrl_params.d_gain_pos * error_dot_x;

    error_theta = y(3) - theta_cmd;
    u = ctrl_params.p_gain_angle * error_theta + ctrl_params.d_gain_angle * ?;

end