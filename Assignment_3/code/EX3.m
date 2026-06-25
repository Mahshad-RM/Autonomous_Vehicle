close all;
clear;
clc;
rosshutdown

rosinit('http://10.211.55.17:11311')

% connect to GAZEBO
gazebo = ExampleHelperGazeboCommunicator; % create communication object

% add objects in GAZEBO

% Define a "red sphere" (#c83030) of 0.1m radius, 6m on the left
redSphere = ExampleHelperGazeboModel("RedSphere");
sphereLink = addLink(redSphere, "sphere", 0.1, "color", [200/255 48/255 48/255 1]); % Type, radius, color
spawnModel(gazebo, redSphere, [0 -6 0.1]); % Position: 6m left

% Define a "purple sphere" (#c80067) of 0.2m radius, 6m in front
purpleSphere = ExampleHelperGazeboModel("PurpleSphere");
sphereLink = addLink(purpleSphere, "sphere", 0.2, "color", [200/255 0 103/255 1]); % Type, radius, color
spawnModel(gazebo, purpleSphere, [6 0 0.2]); % Position: 6m in front

%%% Detect IMAGE

%%% simulink (from TurtleBotObjectTrackingExample.mlx)

blueMax = 120;  % Maximum permissible deviation from pure blue
darkMin = 50;   % Minimum acceptable darkness value

pub = rospublisher('/my_topic', 'geometry_msgs/Point');
msg = rosmessage(pub);
msg.X = 320;
msg.Y = 240;
send(pub, msg);

%% --------------------- Load Saved Bag ---------------------
bag = rosbag('/Users/mahshadrastegarmoghaddam/shadi/test3.bag');

odomBag= select(bag, 'Topic', '/odom');
odomMsgs = readMessages(odomBag, 'DataFormat', 'struct');

centerBag= select(bag, 'Topic', '/my_topic');
centerMsgs = readMessages(centerBag, 'DataFormat', 'struct');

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


ncenter=length(centerMsgs);
center=zeros(ncenter);
for i = 1:ncenter
    center(i) = centerMsgs{i}.X;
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
xlim([-6 6]);   % set x-axis range from -10 to 10
ylim([-7 1]);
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

figure(3)
    plot(center)
xlabel('Time [s]');
ylabel('center position');
title('Center Position Of Red Ball');
grid on;