function dy = nonlinear_model(t, y, u, p)
    % States: y(1)=x, y(2)=x_dot, y(3)=theta, y(4)=theta_dot
    % Parameter: p.M, p.m, p.L, p.g, p.d, p.b
    
    det = p.M + p.m * sin(y(3))^2;
    
    % differential equations
    dy = zeros(4,1);
    dy(1) = y(2); % x_dot
    
    % x_ddot
    dy(2) = (1/det) * (u - p.d*y(2) + p.m*p.L*y(4)^2*sin(y(3)) + ...
            (p.b*y(4)*cos(y(3)))/p.L + p.m*p.g*sin(y(3))*cos(y(3)));
            
    dy(3) = y(4); % theta_dot
    
    % theta_ddot
    dy(4) = (1/(p.L*det)) * (-(p.M+p.m)*p.g*sin(y(3)) - ...
            (u - p.d*y(2) + p.m*p.L*y(4)^2*sin(y(3)))*cos(y(3)) - ...
            ((p.M+p.m)*p.b*y(4))/(p.m*p.L));
end