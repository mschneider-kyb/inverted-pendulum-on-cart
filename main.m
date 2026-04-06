
load('data/params.mat');

t0 = 0;
tf = 10;
t_step = 0.01;
tspan = t0:t_step:tf;

y0 = [0; 0; 3; 0];
u = 0;

[t, y] = ode45(@(t, y) nonlinear_model(t, y, u, p), tspan, y0);

plot(t, y(:, 1), t, y(:, 3)) % Plotten von Position (x) und Winkel (theta)
legend('Wagenposition x', 'Pendelwinkel \theta')
xlabel('Zeit [s]')