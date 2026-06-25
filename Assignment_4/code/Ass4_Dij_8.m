% Clear workspace and close figures
clear all
close all
clc

% Read the image and convert it to a binary occupancy grid
% map_rgb = imread('mappa_test_red.png');  % Load the map

map_rgb = imread('map_1_resized.png');  % Load the map
start_pos = [5,1]; % Start position (row, column)
goal_pos = [25,30]; % Goal position (row, column)

% map_rgb = imread('map_2_resized.png');  % Load the map
% start_pos = [3,1]; % Start position (row, column)
% goal_pos = [21,24]; % Goal position (row, column)

% map_rgb = imread('map_3_resized.png');  % Load the map
% start_pos = [15,7]; % Start position (row, column)
% goal_pos = [30,25]; % Goal position (row, column)

% map_rgb = imread('map_4_resized.png');  % Load the map
% start_pos = [1,1]; % Start position (row, column)
% goal_pos = [20,18]; % Goal position (row, column)

BW = im2bw(map_rgb, 0.95);  % Convert image to binary (threshold = 0.95)

% Display the binary map
plot_map(BW)

%% Initialize variables
G = -1 * ones(size(BW,1) * size(BW,2)); % Adjacency matrix (graph representation)
dist = inf * ones(size(BW,1) * size(BW,2),1); % Distance array for Dijkstra
prec = inf * ones(size(BW,1) * size(BW,2),1); % Predecessor array
nodelist = -1 * ones(size(BW,1) * size(BW,2),1); % Nodes to visit

%% Graph Construction with Diagonals
for i = 1:size(BW,1)
    for j = 1:size(BW,2)
        if BW(i,j) == 1  % If the cell is free (walkable)
            % Assign the node to itself (distance 0)
            G((i-1) * size(BW,1) + j, (i-1) * size(BW,1) + j) = 0;

            % 4 Cardinal Directions (distance = 1)
            if i+1 <= size(BW,1) && BW(i+1,j) == 1  % Move DOWN
                G((i-1) * size(BW,1) + j, (i+1-1) * size(BW,1) + j) = 1;
            end
            if i-1 > 0 && BW(i-1,j) == 1  % Move UP
                G((i-1) * size(BW,1) + j, (i-1-1) * size(BW,1) + j) = 1;
            end
            if j+1 <= size(BW,2) && BW(i,j+1) == 1  % Move RIGHT
                G((i-1) * size(BW,1) + j, (i-1) * size(BW,1) + j+1) = 1;
            end
            if j-1 > 0 && BW(i,j-1) == 1  % Move LEFT
                G((i-1) * size(BW,1) + j, (i-1) * size(BW,1) + j-1) = 1;
            end

            % 4 Diagonal Directions (distance = sqrt(2))
            if i+1 <= size(BW,1) && j+1 <= size(BW,2) && BW(i+1,j+1) == 1  % Move DOWN-RIGHT
                G((i-1) * size(BW,1) + j, (i+1-1) * size(BW,1) + j+1) = sqrt(2);
            end
            if i+1 <= size(BW,1) && j-1 > 0 && BW(i+1,j-1) == 1  % Move DOWN-LEFT
                G((i-1) * size(BW,1) + j, (i+1-1) * size(BW,1) + j-1) = sqrt(2);
            end
            if i-1 > 0 && j+1 <= size(BW,2) && BW(i-1,j+1) == 1  % Move UP-RIGHT
                G((i-1) * size(BW,1) + j, (i-1-1) * size(BW,1) + j+1) = sqrt(2);
            end
            if i-1 > 0 && j-1 > 0 && BW(i-1,j-1) == 1  % Move UP-LEFT
                G((i-1) * size(BW,1) + j, (i-1-1) * size(BW,1) + j-1) = sqrt(2);
            end
        end
    end
end

%% ---------------------- INITIALIZE START & GOAL ----------------------
start = (start_pos(2)-1) * size(BW,1) + start_pos(1); % Convert (row, col) to node index
goal = (goal_pos(2)-1) * size(BW,1) + goal_pos(1); % Convert (row, col) to node index

% Display the map with start and goal points
plot_map(BW)
plot(start_pos(1), start_pos(2), 'sg', 'MarkerFaceColor', 'g') % Green start
plot(goal_pos(1), goal_pos(2), 'sr', 'MarkerFaceColor', 'r') % Red goal

% ---------------------- DIJKSTRA'S ALGORITHM ----------------------
dist(start) = 0; % Distance to start node is 0
act_node = start; % Start from the initial node

% Initialize variables for tracking analyzed nodes and sequence
total_nodes_analyzed = 0;
actual_nodes_sequence = [];

[~, con_nodes] = find(G(act_node,:) > 0); % Find connected nodes
nodelist(con_nodes,1) = 1; % Mark them to visit
nodelist(act_node,1) = 0; % Mark the current node as visited

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0 % Visit all connected nodes
        if dist(con_nodes(i_con)) > dist(act_node) + G(act_node, con_nodes(i_con))
            dist(con_nodes(i_con)) = dist(act_node) + G(act_node, con_nodes(i_con)); % Update distance
            prec(con_nodes(i_con)) = act_node; % Update predecessor
        end
        i_con = i_con - 1;
    end
 
    % Plot progress
    plot_runtime(act_node, BW)
    
    % Find next node to visit (with shortest distance)
    [min_val, ~] = min(dist(nodelist(:,1) == 1));
    new_nodes = find(dist == min_val);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i), 1) ~= 1 
        tmp_i = tmp_i + 1; % Find the next best node
    end    
    act_node = new_nodes(tmp_i); % Move to new node
    nodelist(act_node,1) = 0; % Mark as visited
    [~, con_nodes] = find(G(act_node,:) > 0); % Get connected nodes
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0
            nodelist(con_nodes(i_con),1) = 1; % Mark new nodes to visit
        end
        i_con = i_con - 1;
    end
    % Update total nodes analyzed and sequence
    total_nodes_analyzed = total_nodes_analyzed + 1;
    actual_nodes_sequence = [actual_nodes_sequence; act_node];
end

% ---------------------- BACKTRACK SHORTEST PATH ----------------------
if dist(goal) < inf
    sol_id = goal;
    path = [];
    while sol_id ~= start
        path = [sol_id path];
        sol_id = prec(sol_id);
    end
    path = [sol_id path];

    % Plot shortest path
    for i = 1:length(path)
        index = path(i);
        row = mod(index - 1, size(BW,1)) + 1;
        col = floor((index - 1) / size(BW,1)) + 1;
        plot(row, col, 'or', 'MarkerFaceColor', 'r');
    end
title('shortest path');
else 
    disp('No solution found')
end

% Display total number of nodes analyzed
disp(['Total number of nodes analyzed: ', num2str(total_nodes_analyzed)]);

% Plot the sequence of actual nodes computed
plot_map(BW);
hold on;
for i = 1:length(actual_nodes_sequence)
    index = actual_nodes_sequence(i);
    row = mod(index - 1, size(BW,1)) + 1;
    col = floor((index - 1) / size(BW,1)) + 1;
    plot(row, col, 'ob', 'MarkerFaceColor', 'b');
end
title('Sequence of Actual Nodes Computed');
hold off;
