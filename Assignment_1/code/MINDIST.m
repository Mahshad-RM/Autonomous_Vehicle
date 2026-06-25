clc;
clear all;
close all;

%% Load the bag file
bag = rosbag('/Users/mr/Desktop/POLIMI/Third SEM/Automation/Lab/Ass_1/ex_A1.bag');

%% --------------------- Part 1: Minimum Distance from LaserScan ---------------------
laserBag = select(bag, 'Topic', '/scan');
laserMsgs = readMessages(laserBag, 'DataFormat', 'struct');

nLaserMsgs = length(laserMsgs);
minDistances = zeros(nLaserMsgs, 1);
laserTimes = zeros(nLaserMsgs, 1);

for i = 1:nLaserMsgs
    msg = laserMsgs{i};
    ranges = msg.Ranges;

    validRanges = ranges(isfinite(ranges)); 
    minDistances(i) = min(validRanges, [], 'omitnan'); % Avoid errors if empty

    laserTimes(i) = double(msg.Header.Stamp.Sec) + double(msg.Header.Stamp.Nsec) * 1e-9;
end

figure;
plot(laserTimes, minDistances, '-o', 'Color', [0.3, 0, 0.5], 'LineWidth', 1.2);
xlabel('Time [s]');
ylabel('Minimum Distance [m]');
title('Minimum Distance to Obstacles Over Time');
grid on;

%% --------------------- Part 2: Estimated Velocity from Odometry ---------------------
odomBag = select(bag, 'Topic', '/odom');
odomMsgs = readMessages(odomBag, 'DataFormat', 'struct');

nOdomMsgs = length(odomMsgs);
estLinVel = zeros(nOdomMsgs-1, 1);
estAngVel = zeros(nOdomMsgs-1, 1);
odomTimes = zeros(nOdomMsgs, 1);
positions = zeros(nOdomMsgs, 2);
yawAngles = zeros(nOdomMsgs, 1);
dt_values = zeros(nOdomMsgs - 1, 1);

for i = 1:nOdomMsgs
    msg = odomMsgs{i};
    positions(i, :) = [msg.Pose.Pose.Position.X, msg.Pose.Pose.Position.Y];

    q = msg.Pose.Pose.Orientation;
    yawAngles(i) = atan2(2 * (q.W * q.Z + q.X * q.Y), 1 - 2 * (q.Y^2 + q.Z^2));

    odomTimes(i) = double(msg.Header.Stamp.Sec) + double(msg.Header.Stamp.Nsec) * 1e-9;
end

odomTimes = odomTimes - odomTimes(1); % Normalize timestamps

for i = 1:nOdomMsgs - 1
    dt = odomTimes(i + 1) - odomTimes(i);
    dt_values(i) = dt; % Store dt for later averaging

    if dt > 0
        dx = positions(i + 1, 1) - positions(i, 1);
        dy = positions(i + 1, 2) - positions(i, 2);
        estLinVel(i) = sqrt(dx^2 + dy^2) / dt;

        dyaw = yawAngles(i + 1) - yawAngles(i);
        dyaw = mod(dyaw + pi, 2 * pi) - pi;
        estAngVel(i) = dyaw / dt;
    else
        estLinVel(i) = NaN;
        estAngVel(i) = NaN;
    end
end

twistLinVel = zeros(nOdomMsgs-1, 1);
twistAngVel = zeros(nOdomMsgs-1, 1);

for i = 1:nOdomMsgs-1
    msg = odomMsgs{i};
    twistLinVel(i) = msg.Twist.Twist.Linear.X;
    twistAngVel(i) = msg.Twist.Twist.Angular.Z;
end

%% PLOTS
figure;
plot(positions(:,1), positions(:,2), 'b-', 'LineWidth', 2); hold on;

% Mark the start point in red
plot(positions(1,1), positions(1,2), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'g');

% Mark the end point in green
plot(positions(end,1), positions(end,2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'r');

xlabel('X Position [m]');
ylabel('Y Position [m]');
title('Trajectory from Bag Odometry Data');
grid on;
legend('Odometry Trajectory', 'Start Point', 'End Point');
hold off;


figure;
subplot(2,1,1);
plot(odomTimes(1:end-1), estLinVel, 'b-', 'LineWidth', 1.5); hold on;
plot(odomTimes(1:end-1), twistLinVel, 'r--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Linear Velocity [m/s]');
title('Estimated vs. twist Linear Velocity');
legend('Estimated', 'twist');
grid on;

subplot(2,1,2);
plot(odomTimes(1:end-1), estAngVel, 'b-', 'LineWidth', 1.5); hold on;
plot(odomTimes(1:end-1), twistAngVel, 'r--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Angular Velocity [rad/s]');
title('Estimated vs. twist Angular Velocity');
legend('Estimated', 'twist');
grid on;

%%  Connect to the TurtleBot 
tbot = turtlebot('http://10.211.55.17:11311');

% Assign the topic to control the TurtleBot's velocity
tbot.Velocity.TopicName = '/cmd_vel';

% Set desired publishing rate based on odometry timestamps
desiredRate = 1/mean(dt_values);  % Hz, or you can use dynamic rate from odomTimes
rate = rateControl(desiredRate);
reset(rate);

% Publish the estimated velocities as /cmd_vel
disp('Publishing estimated /cmd_vel...');

for i = 1:length(twistLinVel)
    % Set the robot's velocity (linear and angular)
    setVelocity(tbot, twistLinVel(i), twistAngVel(i));
    
    % Optionally capture and display image from the robot
    % img = getColorImage(tbot);
    % imshow(img);
    
    % Wait for the next iteration to match the desired rate
    waitfor(rate);
end
setVelocity(tbot, 0, 0);
disp('Finished publishing /cmd_vel');

%% --------------------- Load New Bag with /cmd_vel ---------------------
bag = rosbag('/Users/mahshadrastegarmoghaddam/shadi/EXAM_test.bag');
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

odomBagNEW = select(bag, 'Topic', '/odom');
odomMsgsNEW = readMessages(odomBagNEW, 'DataFormat', 'struct');

nOdomMsgsNEW = length(odomMsgsNEW);
odomTimesNEW = zeros(nOdomMsgsNEW, 1);
odomLinVelNEW = zeros(nOdomMsgsNEW, 1);
odomAngVelNEW = zeros(nOdomMsgsNEW, 1);
positionsNEW = zeros(nOdomMsgsNEW, 2);
yawAnglesNEW = zeros(nOdomMsgsNEW, 1);
OffSet_x=positions(1,1);
OffSet_y=positions(1,2);

for i = 1:nOdomMsgsNEW
    msgNEW = odomMsgsNEW{i};
    positionsNEW(i, :) = [msgNEW.Pose.Pose.Position.X+OffSet_x, msgNEW.Pose.Pose.Position.Y+OffSet_y];

    qNEW = msgNEW.Pose.Pose.Orientation;
    yawAnglesNEW(i) = atan2(2 * (qNEW.W * qNEW.Z + qNEW.X * qNEW.Y), 1 - 2 * (qNEW.Y^2 + qNEW.Z^2));

    odomLinVelNEW(i) = msgNEW.Twist.Twist.Linear.X;
    odomAngVelNEW(i) = msgNEW.Twist.Twist.Angular.Z;

    odomTimesNEW(i) = double(msgNEW.Header.Stamp.Sec) + double(msgNEW.Header.Stamp.Nsec) * 1e-9;
end
odomTimesNEW = odomTimesNEW - odomTimesNEW(1);

figure(5);
clf
subplot(2,1,1);
plot(cmdVelTimes, cmdLinVel, 'r--', 'LineWidth', 1.5); hold on;
% plot((odomTimes(1:end-1)+0.5)*1.025, twistLinVel, 'b--', 'LineWidth', 1.5);
plot((odomTimes(1:end-1)), twistLinVel, 'b--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Linear Velocity [m/s]');
title('Comparison: /cmd vel vs. /odom Linear Velocity');
legend('/cmd-vel', '/odom.Twist');
grid on;

subplot(2,1,2);
plot(cmdVelTimes, cmdAngVel, 'r--', 'LineWidth', 1.5); hold on;
plot((odomTimes(1:end-1)), twistAngVel, 'b--', 'LineWidth', 1.5);
% plot((odomTimes(1:end-1)+0.5)*1.024, twistAngVel, 'b--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Angular Velocity [rad/s]');
title('Comparison: /cmd vel vs. /odom Angular Velocity');
legend('/cmd-vel', '/odom.Twist');
grid on;

figure(6);
plot(positionsNEW(:,1), positionsNEW(:,2), 'k-', 'LineWidth', 2); hold on;
plot(positions(:,1), positions(:,2), 'b-', 'LineWidth', 2);
xlabel('X Position [m]');
ylabel('Y Position [m]');
title('Comparison Trajectory from new-odom vs. refrence-odom ');
grid on;
legend('new-odom' , 'refrence-odom');
%% 
subplot(2,1,1);
plot(cmdVelTimes, cmdLinVel, 'r--', 'LineWidth', 1.5); hold on;
plot((odomTimes(1:end-1)), twistLinVel, 'b--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Linear Velocity [m/s]');
title('Comparison: /cmd vel vs. /odom Linear Velocity');
legend('/cmd-vel', '/odom.Twist');
grid on;

subplot(2,1,2);
plot(cmdVelTimes, cmdAngVel, 'r--', 'LineWidth', 1.5); hold on;
plot((odomTimes(1:end-1)), twistAngVel, 'b--', 'LineWidth', 1.5);
xlabel('Time [s]');
ylabel('Angular Velocity [rad/s]');
title('Comparison: /cmd vel vs. /odom Angular Velocity');
legend('/cmd-vel', '/odom.Twist');
grid on;
