function plot_comparison_wrapper(results_struct, y_set)
    figure('Name', 'Controller Comparison: LQR vs PD vs MPC', 'Color', 'w');
    % Create a 2x3 tiled layout
    tlo = tiledlayout(2, 3, 'TileSpacing', 'Compact', 'Padding', 'Compact');
    
    controllers = {'lqr', 'pd', 'mpc'};
    titles = {'LQR Control', 'PD Control', 'MPC (Multiple Shooting)'};

    % Prepare axes handles in the 2x3 grid
    % Row 1: Tiles 1, 2, 3 | Row 2: Tiles 4, 5, 6
    for i = 1:3
        % Create axes for this specific controller
        ax_top = nexttile(i);     % Top row for position
        ax_bot = nexttile(i + 3); % Bottom row for angle
        
        data = results_struct.(controllers{i});
        
        % CALL YOUR ORIGINAL FUNCTION
        % We pass the specific axes handles so plot_results knows where to draw
        plot_results(data.t, data.y, y_set, ax_top, ax_bot);
        
        % Override the title to show which controller is active
        title(ax_top, titles{i});
    end
    
    % Link all X-axes so zooming in one plot zooms all
    linkaxes(findall(gcf, 'Type', 'axes'), 'x');

    % save plot
    targetFolder = fullfile(pwd, 'data', 'plots');
    if ~exist(targetFolder, 'dir')
        mkdir(targetFolder);
    end

    fileName = 'controller_comparison.png';
    fullPath = fullfile(targetFolder, fileName);
    exportgraphics(gcf, fullPath, 'Resolution', 300);
    fprintf('Plot saved to: %s\n', fullPath);
end