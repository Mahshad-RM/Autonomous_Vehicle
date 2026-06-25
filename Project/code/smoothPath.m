function [x_smooth, y_smooth] = smoothPath(path, smoothness, numPoints)
%SMOOTHPATH Smooths a 2D path using smoothing splines
%
% Inputs:
%   path       - Nx2 matrix of [x, y] waypoints
%   smoothness - Smoothing parameter (larger = smoother, e.g., 1e-4 to 1e-1)
%   numPoints  - Number of points in the smoothed path (e.g., 500)
%
% Outputs:
%   x_smooth, y_smooth - Smoothed x and y arrays

    if nargin < 2
        smoothness = 1e-3;  % default smoothing parameter
    end
    if nargin < 3
        numPoints = 500;   % default number of points in the smoothed path
    end

    x = path(:,1);
    y = path(:,2);
    
    % Normalize arc length parameter
    dist = [0; cumsum(sqrt(diff(x).^2 + diff(y).^2))];
    t = dist / dist(end);  % normalized [0,1]

    % Smoothing splines
    sp_x = spaps(t, x', smoothness);
    sp_y = spaps(t, y', smoothness);

    % Evaluate smooth path
    t_fine = linspace(0, 1, numPoints);
    x_smooth = fnval(sp_x, t_fine);
    y_smooth = fnval(sp_y, t_fine);

    % Optionally plot for visualization
    figure(12);
    plot(x, y, 'ro--', 'DisplayName', 'Original Path');
    hold on;
    plot(x_smooth, y_smooth, 'b-', 'LineWidth', 2, 'DisplayName', 'Smoothed Path');
    legend;
    xlabel('X');
    ylabel('Y');
    axis equal;
    grid on;
    title('2D Path Smoothing');
end