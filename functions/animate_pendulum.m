function animate_pendulum(t, y, p, save_gif)
    % ANIMATE_PENDULUM Creates a real-time visual representation of the system.
    %   t: Time vector from ODE solver (s)
    %   y: State matrix [x, x_dot, theta, theta_dot]
    %   p: Struct containing physical parameters (L, M, m)

    % Initialize figure window
    if nargin < 4, save_gif = false; end
    fig = figure('Name', 'Digital Twin: Inverted Pendulum', 'Color', 'w');
    hold on;
    axis equal;
    grid on;

    % --- GIF Setup ---
    if save_gif
        targetFolder = fullfile(pwd, 'data', 'plots');
        if ~exist(targetFolder, 'dir'), mkdir(targetFolder); end
        gif_filename = fullfile(targetFolder, 'pendulum_animation.gif');
       
        frame_stride = 5; % Downsampling
    end
    
    % Set axis limits based on cart travel and pole length
    % Ensure the view is wide enough to see the movement
    view_margin = 1.0;
    xlim([min(y(:,1)) - view_margin, max(y(:,1)) + view_margin]);
    ylim([-p.L * 1.5, p.L * 1.5]);
    xlabel('Position [m]');
    ylabel('Height [m]');

    % Define geometric dimensions for the cart
    cart_w = 0.5; % Cart width
    cart_h = 0.25; % Cart height
    
    % Create graphical objects (Handles)
    % Cart: represented as a rectangle
    h_cart = rectangle('Position', [y(1,1)-cart_w/2, -cart_h/2, cart_w, cart_h], ...
                       'Curvature', 0.1, 'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'k');
    
    % Pole: represented as a line from cart center to mass
    h_pole = line([y(1,1), y(1,1) + p.L*sin(y(1,3))], ...
                  [0, -p.L*cos(y(1,3))], 'Color', [0.8 0.2 0.2], 'LineWidth', 4);
    
    % Mass: represented as a circle at the end of the pole
    h_mass = plot(y(1,1) + p.L*sin(y(1,3)), -p.L*cos(y(1,3)), ...
                  'o', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k');

    % Text label for status tracking
    h_status = title(sprintf('Time: %.2f s | Angle: %.2f deg', t(1), rad2deg(y(1,3))));

    % Animation Loop
    for i = 1:length(t)
        % Check if the user closed the figure window to prevent errors
        if ~isvalid(fig), break; end
        
        % Calculate current kinematics
        current_x = y(i, 1);
        current_theta = y(i, 3);
        
        % Tip of the pendulum coordinates
        px = current_x + p.L * sin(current_theta);
        py = -p.L * cos(current_theta);
        
        % Update graphical object properties
        set(h_cart, 'Position', [current_x - cart_w/2, -cart_h/2, cart_w, cart_h]);
        set(h_pole, 'XData', [current_x, px], 'YData', [0, py]);
        set(h_mass, 'XData', px, 'YData', py);
        set(h_status, 'String', sprintf('Time: %.2f s | Angle: %.2f deg', t(i), rad2deg(current_theta)));
        
        % Force immediate refresh of the figure
        drawnow limitrate;

        % --- Get frame for GIF ---
        if save_gif
            frame = getframe(fig);
            im = frame2im(frame);
            [imind, cm] = rgb2ind(im, 256); 

            % Write in file
            if i == 1
                imwrite(imind, cm, gif_filename, 'gif', 'Loopcount', inf, 'DelayTime', t(frame_stride+1)-t(1));
            else
                % Following iterations: append frame
                imwrite(imind, cm, gif_filename, 'gif', 'WriteMode', 'append', 'DelayTime', t(i)-t(max(1,i-frame_stride)));
            end
        end
        
        % Synchronize animation speed with simulation time
        if ~save_gif && i < length(t)
            pause(t(i+1) - t(i));
        end
    end
end