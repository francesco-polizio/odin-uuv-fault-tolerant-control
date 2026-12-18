function animationODIN(p_real, p_des, R_mat, stl_file)
    % p_real: N x 3 matrix of the real position
    % p_des: N x 3 matrix of the desired trajectory
    % R_mat: 3 x 3 x N array of rotation matrices
    % stl_file: String containing the filename (e.g., 'ODIN.stl')

    % Initialize the Figure and 3D Scene
    fig = figure('Name', 'ODIN Trajectory Tracking Analysis', 'Color', 'w', 'Position', [100, 100, 800, 600]);
    hold on; grid on; axis equal; view(3);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('Post-Processing Trajectory Tracking');
    
    % Draw the Static References
    plot3(p_des(1,1), p_des(1,2), p_des(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g', 'DisplayName', 'Start Point');
    plot3(p_des(end,1), p_des(end,2), p_des(end,3), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'DisplayName', 'Target Point');
    plot3(p_des(:,1), p_des(:,2), p_des(:,3), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Desired Trajectory');
    
    % camera locking
    margin = 2; % 2 meters of padding around the trajectory
    xlim([min(p_des(:,1)) - margin, max(p_des(:,1)) + margin]);
    ylim([min(p_des(:,2)) - margin, max(p_des(:,2)) + margin]);
    zlim([min(p_des(:,3)) - margin, max(p_des(:,3)) + margin]);
    
    axis manual; 
    

    real_trail = plot3(p_real(1,1), p_real(1,2), p_real(1,3), 'b-', 'LineWidth', 2, 'DisplayName', 'Real Trajectory');
    legend('Location', 'best');

    % Load the STL Model
    TR = stlread(stl_file);
    v_base = TR.Points;
    
    
    % Center the CAD on the geometric center of its bounding box
    center_pt = (max(v_base) + min(v_base)) / 2;
    v_base = v_base - center_pt;
    
    % Force the physical length 
    % If the trajectory is very long, to make the submarine to be more visible,
    % increase this number (e.g., to 2.0 or 3.0 meters).
    odin_length_meters = 2.0; 
    
    % Find the current maximum dimension of the STL
    current_max_dim = max(max(v_base) - min(v_base)); 
    
    % Scale it mathematically
    v_base = v_base * (odin_length_meters / current_max_dim);
    

    
    faces = TR.ConnectivityList;
    odin_patch = patch('Faces', faces, 'Vertices', v_base, ...
                       'FaceColor', [0.5 0.5 0.6], 'EdgeColor', 'none', ...
                       'FaceLighting', 'gouraud');
    camlight('headlight'); 
    material('metal');

    % Animation Engine
    N_samples = size(p_real, 1);
    step_frame = max(1, floor(N_samples / 500)); 

    %preparation for recording
    v = VideoWriter('ODIN_animation.mp4', 'MPEG-4');
    v.FrameRate = 30;
    v.Quality = 95;
    open(v);
    
    for k = 1 : step_frame : N_samples
        pos_k = p_real(k, :);
        R_k = R_mat(:, :, k);
        
        v_new = (R_k * v_base')' + pos_k; 
        
        set(odin_patch, 'Vertices', v_new);
        set(real_trail, 'XData', p_real(1:k, 1), 'YData', p_real(1:k, 2), 'ZData', p_real(1:k, 3));
        
        drawnow;
        
        %saving for recording
        frame = getframe(fig);
        writeVideo(v, frame);
    end
    
    % Final frame
    v_new = (R_mat(:, :, end) * v_base')' + p_real(end, :);
    set(odin_patch, 'Vertices', v_new);
    set(real_trail, 'XData', p_real(:, 1), 'YData', p_real(:, 2), 'ZData', p_real(:, 3));
    drawnow;
    %saving for recording
    frame = getframe(fig);
    writeVideo(v, frame);
    close(v);
end