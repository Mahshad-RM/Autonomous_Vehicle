function [waypoints, x, y, theta] = parse_waypoints()
% Extracts x, y, theta from the loaded waypoints
    load poses.mat
    u = turtlebot3_data;
    x = u(:,1);
    y = u(:,2);
    theta = u(:,3);
    waypoints = u;
end