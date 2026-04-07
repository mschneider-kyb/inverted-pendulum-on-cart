function plot_results(t, y, y_set, ax1, ax2)
    % If ax1 and ax2 are not provided, create a new figure and subplots
    if nargin < 4
        figure('Name', 'System Performance', 'Color', 'w', 'Position', [100, 100, 800, 600]);
        ax1 = subplot(2, 1, 1);
        ax2 = subplot(2, 1, 2);
    end

    % --- Subplot 1: Cart Position ---
    plot(ax1, t, y(:, 1), 'b', 'LineWidth', 1.5, 'DisplayName', 'Current x');
    hold(ax1, 'on');
    line(ax1, [t(1) t(end)], [y_set(1) y_set(1)], 'Color', 'k', 'LineStyle', '--', ...
        'LineWidth', 1, 'DisplayName', 'Setpoint');
    grid(ax1, 'on');
    ylabel(ax1, 'Position x [m]');
    title(ax1, 'Cart Position Control');

    % --- Subplot 2: Pendulum Angle ---
    plot(ax2, t, y(:, 3), 'r', 'LineWidth', 1.5, 'DisplayName', 'Current \theta');
    hold(ax2, 'on');
    line(ax2, [t(1) t(end)], [y_set(3) y_set(3)], 'Color', 'k', 'LineStyle', '--', ...
        'LineWidth', 1, 'DisplayName', 'Setpoint');
    
    if y_set(3) > 3
        ylim(ax2, [0, 2*pi]); 
    else
        ylim(ax2, [-pi, pi]);
    end
    
    grid(ax2, 'on');
    ylabel(ax2, 'Angle \theta [rad]');
    xlabel(ax2, 'Time [s]');
    title(ax2, 'Pendulum Angle Control');
end