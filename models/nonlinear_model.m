function dy = nonlinear_model(y, u, p)
    % States: y(1)=x, y(2)=x_dot, y(3)=theta, y(4)=theta_dot
    % Parameter: p.M, p.m, p.L, p.g, p.d, p.b
    
    det = p.M + p.m * sin(y(3))^2;
    
    % differential equations
    dy1 = y(2); % x_dot
    
    % x_ddot
    dy2 = (1/det) * (u - p.d*y(2) + p.m*p.L*y(4)^2*sin(y(3)) + ...
            (p.b*y(4)*cos(y(3)))/p.L + p.m*p.g*sin(y(3))*cos(y(3)));
            
    dy3 = y(4); % theta_dot
    
    % theta_ddot
    dy4 = (1/(p.L*det)) * (-(p.M+p.m)*p.g*sin(y(3)) - ...
            (u - p.d*y(2) + p.m*p.L*y(4)^2*sin(y(3)))*cos(y(3)) - ...
            ((p.M+p.m)*p.b*y(4))/(p.m*p.L));

    dy = [dy1; dy2; dy3; dy4];
end