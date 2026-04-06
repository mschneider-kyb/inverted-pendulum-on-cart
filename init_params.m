% load parameter
p.g = 9.81;   % [m/s^2] acceleration due to gravity
p.M = 5;     % [Kg] mass of cart
p.m = 0.2;      % [Kg] mass of point mass
p.L = 0.5;      % [m] length of pendulum
p.d = 1.0;    % [N/m/sec] coefficient of friction for cart
p.b = 0.1;    % [Nm*s/rad] viscous coefficient of friction in the joint

% save struct
save('data/params.mat', 'p'); 

fprintf('Parameter successfully saved in data/params.mat.\n');