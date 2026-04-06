function interactive_simulation(t, y, p)
    % INTERACTIVE_SIMULATION Full-featured animation with Play/Pause and Seek Slider.
    % t: Time vector, y: State matrix, p: Parameters struct

    % --- Figure Setup ---
    fig = figure('Name', 'Digital Twin: Interactive Control', 'Color', 'w', ...
                 'Position', [100, 100, 1000, 700]);
    hold on; axis equal; grid on;
    
    view_limit = max(abs(y(:,1))) + p.L;
    xlim([-view_limit, view_limit]);
    ylim([-p.L * 1.5, p.L * 1.5]);
    xlabel('Position [m]'); ylabel('Height [m]');

    % --- Graphical Objects ---
    cart_w = 0.5; cart_h = 0.25;
    h_cart = rectangle('Position', [y(1,1)-cart_w/2, -cart_h/2, cart_w, cart_h], ...
                       'Curvature', 0.1, 'FaceColor', [0.3 0.3 0.3]);
    h_pole = line([0, 0], [0, 0], 'Color', [0.8 0.2 0.2], 'LineWidth', 4);
    h_mass = plot(0, 0, 'o', 'MarkerSize', 12, 'MarkerFaceColor', 'k');
    h_title = title('Press Play to Start');

    % --- UI State Management ---
    is_playing = false;
    current_idx = 1;
    total_steps = length(t);

    % --- UI Components ---
    % Play/Pause Button
    btn_play = uicontrol('Style', 'pushbutton', 'String', 'Play', ...
        'Position', [50, 20, 80, 30], 'Callback', @toggle_play);

    % Slider for Manual Seeking
    sld = uicontrol('Style', 'slider', 'Min', 1, 'Max', total_steps, ...
        'Value', 1, 'Position', [150, 25, 700, 20], 'Callback', @slider_callback);

    % --- Core Functions ---
    function update_graphics(idx)
        % Updates the visual state based on index
        cx = y(idx, 1);
        theta = y(idx, 3);
        px = cx + p.L * sin(theta);
        py = -p.L * cos(theta);
        
        % Update positions of graphical objects
        set(h_cart, 'Position', [cx - cart_w/2, -cart_h/2, cart_w, cart_h]);
        set(h_pole, 'XData', [cx, px], 'YData', [0, py]);
        set(h_mass, 'XData', px, 'YData', py);
        set(h_title, 'String', sprintf('Time: %.2f s | Angle: %.2f°', t(idx), rad2deg(theta)));
        
        % --- DYNAMIC CAMERA (Follow-Cam Logic) ---
        % Define a fixed window size around the cart (e.g., 2 meters to each side)
        cam_window = 2.0; 
        
        % Update axes limits to follow the cart position (cx)
        % This ensures the pendulum remains large and visible
        xlim([cx - cam_window, cx + cam_window]);
        
        % Keep vertical limits stable relative to the pendulum length
        ylim([-p.L * 1.5, p.L * 1.5]);
        
        % Force update
        drawnow limitrate;
    end

    function toggle_play(src, ~)
        is_playing = ~is_playing;
        if is_playing
            src.String = 'Pause';
            run_animation();
        else
            src.String = 'Play';
        end
    end

    function slider_callback(src, ~)
        is_playing = false; % Stop playback when manually seeking
        btn_play.String = 'Play';
        current_idx = round(src.Value);
        update_graphics(current_idx);
    end

    function run_animation()
        while is_playing && current_idx < total_steps
            current_idx = current_idx + 1;
            set(sld, 'Value', current_idx); % Sync slider with animation
            update_graphics(current_idx);
            
            % Timing synchronization
            pause(t(current_idx) - t(current_idx-1)); 
            
            if ~isvalid(fig), return; end
        end
        if current_idx >= total_steps
            is_playing = false;
            btn_play.String = 'Play';
        end
    end

    % Initial Frame
    update_graphics(1);
end