function plot_results(t, y, y_set)
% PLOT_RESULTS Creates two subplots for cart position and pendulum angle.
%   t     - Time vector from ODE solver
%   y     - State matrix (nx4)
%   y_set - Reference state vector (4x1)

    figure('Name', 'System Performance', 'Color', 'w', 'Position', [100, 100, 800, 600]);

    % Subplot 1: Cart Position
    subplot(2, 1, 1);
    plot(t, y(:, 1), 'b', 'LineWidth', 1.5, 'DisplayName', 'Current x');
    hold on;
    line([t(1) t(end)], [y_set(1) y_set(1)], 'Color', 'k', 'LineStyle', '--', ...
        'LineWidth', 1, 'DisplayName', 'Setpoint');
    grid on;
    ylabel('Position x [m]');
    title('Cart Position Control');
    legend('Location', 'best');

    % Subplot 2: Pendulum Angle
    subplot(2, 1, 2);
    % We use the actual angle from the state vector
    plot(t, y(:, 3), 'r', 'LineWidth', 1.5, 'DisplayName', 'Current \theta');
    hold on;
    line([t(1) t(end)], [y_set(3) y_set(3)], 'Color', 'k', 'LineStyle', '--', ...
        'LineWidth', 1, 'DisplayName', 'Setpoint');
    
    % Optional: Visual helper for the pi-limit
    if y_set(3) > 3
        ylim([0, 2*pi]); 
    else
        ylim([-pi, pi]);
    end
    
    grid on;
    ylabel('Angle \theta [rad]');
    xlabel('Time [s]');
    title('Pendulum Angle Control');
    legend('Location', 'best');
end