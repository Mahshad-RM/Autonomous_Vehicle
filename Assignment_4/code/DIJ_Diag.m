% Clear workspace and close all figures
clear 
close all
clc
%% Load and preprocess map image
% Load the map image and convert it to a binary occupancy grid
map_rgb = imread('mappa_test_red.png'); % Load the map (replace with your map file)
BW = imbinarize(map_rgb, 0.95); % Convert to binary image: 1 for free space, 0 for obstacles

% Display the binary map
plot_map(BW);
title('Binary Map');
hold on;

%% Initialize graph variables
% Create and initialize matrices for graph representation and shortest path calculation
G = -1 * ones(size(BW,1) * size(BW,2)); % Adjacency matrix (connections between nodes)
dist = inf * ones(size(BW,1) * size(BW,2), 1); % Distance array (shortest distance from start node)
prec = inf * ones(size(BW,1) * size(BW,2), 1); % Predecessor array (to trace the path)
nodelist = -1 * ones(size(BW,1) * size(BW,2), 1); % Node status: -1 (unvisited), 0 (visited), 1 (to-visit)

%% Create adjacency matrix with diagonal connections
for i = 1:size(BW,1)
    for j = 1:size(BW,2)
        if BW(i,j) == 1 % If the cell is free space
            % Connect the node to itself
            G((i-1) * size(BW,1) + j, (i-1) * size(BW,1) + j) = 0;

            % Check and connect the node to its 4 neighbors (up, down, left, right)
            if i+1 <= size(BW,1) && BW(i+1,j) == 1
                G((i-1)*size(BW,1) + j, (i+1-1)*size(BW,1) + j) = 1; % Down
            end
            if i-1 > 0 && BW(i-1,j) == 1
                G((i-1)*size(BW,1) + j, (i-1-1)*size(BW,1) + j) = 1; % Up
            end
            if j+1 <= size(BW,2) && BW(i,j+1) == 1
                G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j+1) = 1; % Right
            end
            if j-1 > 0 && BW(i,j-1) == 1
                G((i-1)*size(BW,1) + j, (i-1)*size(BW,1) + j-1) = 1; % Left
            end

            % Add diagonal connections
            if i+1 <= size(BW,1) && j+1 <= size(BW,2) && BW(i+1,j+1) == 1
                G((i-1)*size(BW,1) + j, (i+1-1)*size(BW,1) + j+1) = sqrt(2); % Bottom-right
            end
            if i+1 <= size(BW,1) && j-1 > 0 && BW(i+1,j-1) == 1
                G((i-1)*size(BW,1) + j, (i+1-1)*size(BW,1) + j-1) = sqrt(2); % Bottom-left
            end
            if i-1 > 0 && j+1 <= size(BW,2) && BW(i-1,j+1) == 1
                G((i-1)*size(BW,1) + j, (i-1-1)*size(BW,1) + j+1) = sqrt(2); % Top-right
            end
            if i-1 > 0 && j-1 > 0 && BW(i-1,j-1) == 1
                G((i-1)*size(BW,1) + j, (i-1-1)*size(BW,1) + j-1) = sqrt(2); % Top-left
            end
        end
    end
end

%% Set start and goal positions
start_pos = [1, 1]; % Starting position (row, column)
goal_pos = [30, 30]; % Goal position (row, column)

% Convert (row, column) positions to linear indices
start = (start_pos(2)-1)*size(BW,1) + start_pos(1);
goal = (goal_pos(2)-1)*size(BW,1) + goal_pos(1);

% Visualize the map with start and goal positions
plot(start_pos(2), start_pos(1), 'sg', 'MarkerFaceColor', 'g'); % Green marker for start
plot(goal_pos(2), goal_pos(1), 'sr', 'MarkerFaceColor', 'r'); % Red marker for goal

%% Dijkstra's Algorithm Initialization
dist(start) = 0; % Distance to the start node is 0
act_node = start; % Start with the starting node
[~, con_nodes] = find(G(act_node,:) > 0); % Find neighbors of the starting node
nodelist(con_nodes,1) = 1; % Add neighbors to the visit queue
nodelist(act_node,1) = 0; % Mark the start node as visited

%% Main Loop: Search for the shortest path
while any(nodelist(:,1) == 1) && act_node ~= goal %Continues as long as there are nodes to visit and the goal has not been reached.
    % Update distances to neighbors
    i_con = length(con_nodes); % Number of connected nodes
    while i_con > 0
        cost = G(act_node, con_nodes(i_con)); % Get the connection cost (1 or sqrt(2))
        if dist(con_nodes(i_con)) > dist(act_node) + cost % Check if a shorter path is found
            dist(con_nodes(i_con)) = dist(act_node) + cost; % Update distance
            prec(con_nodes(i_con)) = act_node; % Update predecessor
        end
        i_con = i_con - 1;
    end
   plot_runtime(act_node,BW)
    % Find the next node with the smallest distance
    [min_val, ~] = min(dist(nodelist(:,1) == 1)); % Minimum distance in unvisited nodes
    new_nodes = find(dist == min_val); % Nodes with this minimum distance
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i),1) ~= 1
        tmp_i = tmp_i + 1; % Find the first unvisited node
    end
    act_node = new_nodes(tmp_i); % Select the new active node
    nodelist(act_node,1) = 0; % Mark the new node as visited
    [~, con_nodes] = find(G(act_node,:) > 0); % Find connected nodes
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 % If the node is unvisited
            nodelist(con_nodes(i_con),1) = 1; % Add it to the visit queue
        end
        i_con = i_con - 1;
    end
end

%%% shortest path
if dist(goal)<inf
    sol_id=goal;
    path=[];
    while(sol_id~=start)
        path=[sol_id path];
        sol_id=prec(sol_id);        
    end
    path=[sol_id path];
    %%% plot shortest path
    for i=1:length(path)
        dr_i=0;
        dr_j=path(i);
        while size(BW,1)<dr_j
            dr_i=dr_i+1;
            dr_j=dr_j-size(BW,1);
        end
        dr_i=(dr_i)+1;
        plot(dr_j,dr_i,'or','MarkerFaceColor','r');
    end
else 
    disp('no solution found')
end
