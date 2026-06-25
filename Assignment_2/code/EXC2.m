clear
clc
close all

%% 
% Read the text file
filename = '/Users/mahshadrastegarmoghaddam/shadi/waypoints.txt'; 
data = fileread(filename);

% Split data into lines
lines = strsplit(data, '\n');

% Initialize variables
turtlebot3_data = []; % No predefined (0,0,0) at the start
found_turtlebot3 = false;
% exportVar{1}.Values(:,2).plot
% Process each line
for i = 1:length(lines)
    line = strtrim(lines{i});
    
    % Check for turtlebot3 section
    if contains(line, 'turtlebot3 =')
        found_turtlebot3 = true;
        continue;
    end
    
    % Stop processing if we reach another section
    if found_turtlebot3 && (contains(line, '=') || contains(line, 'turtlesim ='))
        break;
    end
    
    if found_turtlebot3
        % Remove unnecessary characters and normalize delimiters
        line = strrep(line, ',', '.'); % Replace commas with periods (MATLAB decimal format)
        line = strrep(line, ';', ' '); % Replace semicolons with spaces
        parts = strsplit(line, {' ', '\t'}, 'CollapseDelimiters', true);
        
        % Ensure at least 4 parts: index, x, y, theta
        if numel(parts) < 4
            continue;
        end
        
        % Extract x, y, theta (skip first column)
        x = str2double(parts{2});
        y = str2double(parts{3});
        theta_expr = parts{4}; % Extract theta as a string
        
        % Fix missing multiplication in expressions like "5/4pi" -> "5/4*pi"
        theta_expr = regexprep(theta_expr, '([0-9])pi', '$1*pi');
        
        % Convert theta expression (e.g., 'pi/2' -> numerical value)
        theta = eval(theta_expr); 
        
        % Ensure valid numerical values before adding
        if ~isnan(x) && ~isnan(y) && ~isnan(theta)
            turtlebot3_data = [turtlebot3_data; x y theta];
        end
    end
end

% Save extracted data to CSV
output_filename = 'turtlebot3_data.csv';
header = {'x', 'y', 'theta'};
writecell(header, output_filename); % Write header
writematrix(turtlebot3_data, output_filename, 'WriteMode', 'append'); % Append numerical data
turtlebot3_data(12,:) = turtlebot3_data(11,:);
save turtlebot3_data
disp(['Data saved to ', output_filename]);

%% 
clc;
clear;
close all;

% % Define waypoints (x, y, theta)
% waypoints = [0,0,0;
%              5,0,pi/2;
%              5,5,3/4*pi;
%              -5,5,pi/2;
%              -5,5,0;
%              0,0,0;
%              3,3,3/4*pi;
%              -3,0,3/2*pi;
%              0,-3,pi/4;
%              3,0,pi/2;
%              1,4,3/2*pi];

load poses.mat
waypoints = turtlebot3_data;
% waypoints = parse_waypoints();

% Initialize robot parameters
robot = differentialDriveKinematics("TrackWidth", 1, "VehicleInputs", "VehicleSpeedHeadingRate");

% Define goal tolerance
posTolerance = 0.05;
thetaTolerance = 0.05; % Small threshold for angle correction

% Initialize robot state
robotCurrentPose = waypoints(1, :)';

% Visualization setup
figure;
hold on;

% Plot the waypoints
plot(waypoints(:,1), waypoints(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');

% Highlight start and goal
plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g'); % Start
plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r'); % Goal

% Add text labels for each waypoint
for i = 1:size(waypoints, 1)
    text(waypoints(i,1)+0.2, waypoints(i,2)+0.2, sprintf('%d', i), 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
end

% Path line
plot(waypoints(:,1), waypoints(:,2), 'k--');

frameSize = robot.TrackWidth / 0.8;

% Control loop
sampleTime = 0.1;
vizRate = rateControl(1/sampleTime);

for wpIdx = 2:size(waypoints, 1) % Iterate over waypoints

    % Extract target waypoint
    targetPose = waypoints(wpIdx, :)';

    % Path Following Controller
    controller = controllerPurePursuit;
    controller.Waypoints = [robotCurrentPose(1:2)'; targetPose(1:2)'];
    controller.LookaheadDistance = 0.3;
    controller.DesiredLinearVelocity = 0.2;
    controller.MaxAngularVelocity = 0.4;

    % Move towards the waypoint
    while norm(robotCurrentPose(1:2) - targetPose(1:2)) > posTolerance
        % Compute control commands
        [v, omega] = controller(robotCurrentPose);
        v = min(v, 0.2); % Limit velocity
        omega = min(max(omega, -0.4), 0.4); % Limit yaw rate

        % Get velocity update
        vel = derivative(robot, robotCurrentPose, [v, omega]);

        % Update pose
        robotCurrentPose = robotCurrentPose + vel * sampleTime;

        % Update plot
        hold off;
        plot(waypoints(:,1), waypoints(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');
        hold on;
        grid on;
        plot(waypoints(:,1), waypoints(:,2), 'k--');
        plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
        plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
        grid on;
        axis equal;
        xlim([-6 6]);
        ylim([-6 6]);
        % Re-plot waypoint numbers
        for i = 1:size(waypoints, 1)
            text(waypoints(i,1)+0.2, waypoints(i,2)+0.2, sprintf('%d', i), 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
        end

        % Robot position update
        plotTrVec = [robotCurrentPose(1:2); 0];
        plotRot = axang2quat([0 0 1 robotCurrentPose(3)]);
        plotTransforms(plotTrVec', plotRot, 'MeshFilePath', 'groundvehicle.stl', 'Parent', gca, "View", "2D", "FrameSize", frameSize);
        light;

        % Wait for next update
        waitfor(vizRate);
    end

    % Orientation correction at waypoint
    while abs(robotCurrentPose(3) - targetPose(3)) > thetaTolerance
        % Compute angular correction
        omega = 0.4 * sign(targetPose(3) - robotCurrentPose(3));
        v = 0; % Stop movement while rotating

        % Get velocity update
        vel = derivative(robot, robotCurrentPose, [v, omega]);

        % Update pose
        robotCurrentPose = robotCurrentPose + vel * sampleTime;

        % Update plot
        hold off;
        plot(waypoints(:,1), waypoints(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');
        hold on;
        grid on;
        plot(waypoints(:,1), waypoints(:,2), 'k--');
        plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
        plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');

        % Re-plot waypoint numbers
        for i = 1:size(waypoints, 1)
            text(waypoints(i,1)+0.2, waypoints(i,2)+0.2, sprintf('%d', i), 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');
        end

        % Robot position update
        plotTrVec = [robotCurrentPose(1:2); 0];
        plotRot = axang2quat([0 0 1 robotCurrentPose(3)]);
        plotTransforms(plotTrVec', plotRot, 'MeshFilePath', 'groundvehicle.stl', 'Parent', gca, "View", "2D", "FrameSize", frameSize);
        light;

        % Wait for next update
        waitfor(vizRate);
    end

end

disp("Goal Reached");
%%

X_d= turtlebot3_data(:,1);
Y_d=turtlebot3_data(:,2);


% Plot both trajectories
figure;
hold on;

% Plot the actual trajectory (robot's path)
plot(x, y, 'b-', 'LineWidth', 2); % Blue solid line for actual path

% Plot the desired waypoints with a dashed red line
plot(X_d, Y_d, 'r--o', 'LineWidth', 1.5, 'MarkerSize', 6, 'MarkerFaceColor', 'r'); 
% 'r--o' means red dashed line with circle markers

% Add waypoint numbers next to each waypoint
text(X_d(1), Y_d(1), sprintf('1'), 'FontSize', 12, 'Color', 'k', ...
        'HorizontalAlignment', 'right', 'VerticalAlignment', 'cap');
for i = 2:length(X_d)-2
    text(X_d(i), Y_d(i), sprintf('%d', i), 'FontSize', 12, 'Color', 'k', ...
        'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end
text(X_d(11), Y_d(11), sprintf('11'), 'FontSize', 12, 'Color', 'k', ...
        'HorizontalAlignment', 'left', 'VerticalAlignment', 'top');
% Add labels and legend
legend('Actual Path', 'Desired Path (Waypoints)', 'Location', 'best');
xlabel('X Position (m)');
ylabel('Y Position (m)');
title('Robot Trajectory vs. Desired Waypoints');
grid on;

hold off;


%% --------------------- Load Saved Bag ---------------------
bag = rosbag('/Users/mahshadrastegarmoghaddam/shadi/test2.bag');

odomBag= select(bag, 'Topic', '/odom');
odomMsgs = readMessages(odomBag, 'DataFormat', 'struct');

cmdVelBag = select(bag, 'Topic', '/cmd_vel');
cmdVelMsgs = readMessages(cmdVelBag, 'DataFormat', 'struct');

cmdVelTimes = cmdVelBag.MessageList{:,1}; 
cmdVelTimes = cmdVelTimes - cmdVelTimes(1);

numCmdVelMsgs = length(cmdVelMsgs);
cmdLinVel = zeros(numCmdVelMsgs, 1);
cmdAngVel = zeros(numCmdVelMsgs, 1);

for i = 1:numCmdVelMsgs
    msg = cmdVelMsgs{i};
    cmdLinVel(i) = msg.Linear.X;
    cmdAngVel(i) = msg.Angular.Z;
end

nOdomMsgs = length(odomMsgs);
odomTimes = zeros(nOdomMsgs, 1);
positions = zeros(nOdomMsgs, 2);
yawAngles = zeros(nOdomMsgs, 1);

for i = 1:nOdomMsgs
    msg = odomMsgs{i};
    positions(i, :) = [msg.Pose.Pose.Position.X, msg.Pose.Pose.Position.Y];

    q = msg.Pose.Pose.Orientation;
    yawAngles(i) = atan2(2 * (q.W * q.Z + q.X * q.Y), 1 - 2 * (q.Y^2 + q.Z^2));

    odomTimes(i) = double(msg.Header.Stamp.Sec) + double(msg.Header.Stamp.Nsec) * 1e-9;
end

odomTimes = odomTimes - odomTimes(1); % Normalize timestamps


% PLOTS
figure;
plot(positions(:,1), positions(:,2), 'b-', 'LineWidth', 2); hold on;

% Mark the start point in red
plot(positions(1,1), positions(1,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'g');

% Mark the end point in green
plot(positions(end,1), positions(end,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlim([-7 7]);   % set x-axis range from -10 to 10
ylim([-7 7]);
xlabel('X Position [m]');
ylabel('Y Position [m]');
title('Trajectory from Bag Odometry Data');
grid on;
legend('Odometry Trajectory', 'Start Point', 'End Point');
hold off;

figure(2);
clf
subplot(2,1,1);
plot(cmdVelTimes, cmdLinVel, 'b', 'LineWidth', 1.5); hold on;
xlabel('Time [s]');
ylabel('Linear Velocity [m/s]');
title('Linear Velocity');
grid on;

subplot(2,1,2);
plot(cmdVelTimes, cmdAngVel, 'b', 'LineWidth', 1.5); hold on;
% plot((odomTimes(1:end-1)+0.5)*1.024, twistAngVel, 'b--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Angular Velocity [rad/s]');
title('Angular Velocity');
grid on;
