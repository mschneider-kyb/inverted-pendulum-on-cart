function dy = linear_model(t, y, u, A, B)
    % States: y(1)=x, y(2)=x_dot, y(3)=theta, y(4)=theta_dot
    dy = A*y + B*u;
end