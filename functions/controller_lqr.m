function u = controller_lqr(y, y_set, K)
% Standard state-feedback: u = K * error
    error = y - y_set;
    error(3) = atan2(sin(error(3)), cos(error(3)));
    u = -K * error; 
end

