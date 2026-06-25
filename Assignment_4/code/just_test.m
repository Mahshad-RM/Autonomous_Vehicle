%% A* Algorithm Implementation for Pathfinding
clc
clear 
close all

% A*
% Read the image and convert it to a binary occupancy grid
% map_rgb = imread('mappa_test_red.png');  % Load the map

map_rgb = imread('map_1_resized.png');  % Load the map
start_pos = [5,1]; % Start position (row, column)
goal_pos = [15,25]; % Goal position (row, column)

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

% Display map
% plot_map(BW)

% Initialize variables
G = -1 * ones(size(BW,1) * size(BW,2), size(BW,1) * size(BW,2)); % Graph adjacency matrix
dist = inf * ones(size(BW,1) * size(BW,2), 1); % Distance (cost-to-arrival)
f_score = inf * ones(size(BW,1) * size(BW,2), 1); % A* total estimated cost
prec = inf * ones(size(BW,1) * size(BW,2), 1); % Predecessor array
nodelist = -1 * ones(size(BW,1) * size(BW,2), 1); % Nodes to visit
% --------------------------- CREATE GRAPH ---------------------------
for i = 1:size(BW,1)
    for j = 1:size(BW,2)
        if BW(i,j) == 1  % If the cell is free (walkable)
            G((i-1) * size(BW,1) + j, (i-1) * size(BW,1) + j) = 0; % Self
            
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
        end
    end
end
% ---------------------- INITIALIZE START & GOAL ----------------------
start = (start_pos(2)-1) * size(BW,1) + start_pos(1);
goal = (goal_pos(2)-1) * size(BW,1) + goal_pos(1);


% Display start & goal
plot_map(BW)
plot(start_pos(1), start_pos(2), 'sg', 'MarkerFaceColor', 'g')
plot(goal_pos(1), goal_pos(2), 'sr', 'MarkerFaceColor', 'r')
%% ---------------------- A* ALGORITHM ----------------------
dist(start) = 0; % Start node cost is 0
act_node = start; 

% Compute heuristic function for all nodes (Manhattan Distance)
h_score = inf * ones(size(BW,1) * size(BW,2), 1);
for i = 1:size(BW,2)
    for j = 1:size(BW,1)
        if BW(j,i) == 1  % If walkable
            node_index = (j-1) * size(BW,1) + i;
            h_score(node_index) = abs(goal_pos(1) - i) + abs(goal_pos(2) - j); %Manhattan Distance
        end
    end
end


% Initialize f_score = g_score + h_score
f_score(start) = h_score(start);

[~, con_nodes] = find(G(act_node,:) > 0);
nodelist(con_nodes,1) = 1;
nodelist(act_node,1) = 0;

% Initialize variables for tracking analyzed nodes and sequence
total_nodes_analyzed = 0;
actual_nodes_sequence = [];

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0  
        new_cost = dist(act_node) + 1; % Only moving 1 step
        if new_cost < dist(con_nodes(i_con)) 
            dist(con_nodes(i_con)) = new_cost; % Update cost
            prec(con_nodes(i_con)) = act_node; 
            f_score(con_nodes(i_con)) = dist(con_nodes(i_con)) + h_score(con_nodes(i_con)); % Update A* cost
        end
        i_con = i_con - 1;
    end
    
    % Plot progress
    plot_runtime(act_node, BW)
    
    % Select next node with lowest f_score
    min_f = min(f_score(nodelist(:,1) == 1));
    new_nodes = find(f_score == min_f);
    tmp_i = 1;
    while nodelist(new_nodes(tmp_i), 1) ~= 1 
        tmp_i = tmp_i + 1;
    end    
    act_node = new_nodes(tmp_i); 
    nodelist(act_node,1) = 0;
    [~, con_nodes] = find(G(act_node,:) > 0);
    i_con = length(con_nodes);
    while i_con > 0
        if nodelist(con_nodes(i_con),1) ~= 0 %If it's not already closed, mark it as open (set to 1 in nodelist).
            nodelist(con_nodes(i_con),1) = 1; % This ensures neighbors will be considered in the next iteration.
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
        dr_i = 0;
        dr_j = path(i);
        while size(BW,1) < dr_j
            dr_i = dr_i + 1;
            dr_j = dr_j - size(BW,1);
        end
        dr_i = dr_i + 1;
        plot(dr_j, dr_i, 'or', 'MarkerFaceColor', 'r');
    end
    title('shortest path');
else 
    disp('No solution found')
end

% Display total number of nodes analyzed
disp(['Total number of nodes analyzed: ', num2str(total_nodes_analyzed)]);

% Plot the sequence of actual nodes computed
figure;
plot_map(BW);
hold on;
for i = 1:length(actual_nodes_sequence)
    dr_i = 0;
    dr_j = actual_nodes_sequence(i);
    while size(BW,1) < dr_j
        dr_i = dr_i + 1;
        dr_j = dr_j - size(BW,1);
    end
    dr_i = dr_i + 1;
    plot(dr_j, dr_i, 'ob', 'MarkerFaceColor', 'b');
end
title('Sequence of Actual Nodes Computed');
hold off;

%% 
