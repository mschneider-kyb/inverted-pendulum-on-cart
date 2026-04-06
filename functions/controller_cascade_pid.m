function u = controller_pid(y, y_set, p_gain)
    error_theta = y_set(3) - y(3);
    u = p_gain * error_theta; 
end