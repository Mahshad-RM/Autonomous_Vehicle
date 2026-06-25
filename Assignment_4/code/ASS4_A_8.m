%% A* with diagonal
clear all
close all
clc

% Read the image and convert it to a binary occupancy grid
% map_rgb = imread('mappa_test_red.png');  % Load the map

% map_rgb = imread('map_1_resized.png');  % Load the map
% start_pos = [5,1]; % Start position (row, column)
% goal_pos = [25,30]; % Goal position (row, column)

% map_rgb = imread('map_2_resized.png');  % Load the map
% start_pos = [4,1]; % Start position (row, column)
% goal_pos = [21,24]; % Goal position (row, column)

% map_rgb = imread('map_3_resized.png');  % Load the map
% start_pos = [15,8]; % Start position (row, column)
% goal_pos = [30,25]; % Goal position (row, column)

map_rgb = imread('map_4_resized.png');  % Load the map
start_pos = [1,1]; % Start position (row, column)
goal_pos = [20,18]; % Goal position (row, column)

% start = (start_pos(2)-1) * num_rows + start_pos(1);
% goal = (goal_pos(2)-1) * num_rows + goal_pos(1);

BW = im2bw(map_rgb, 0.95);


% Display map
plot_map(BW)

% Grid size
[num_rows, num_cols] = size(BW);
num_nodes = num_rows * num_cols;

% Initialize Graph adjacency matrix
G = -1 * ones(num_nodes, num_nodes);  % Adjacency matrix
dist = inf * ones(num_nodes, 1);      % Distance ( cost from the start to each node)
f_score = inf * ones(num_nodes, 1);   % A* total estimated cost
prec = inf * ones(num_nodes, 1);      % Predecessor array
nodelist = -1 * ones(num_nodes, 1);   % Nodes to visit

% g(n) = actual cost from start to node n
% h(n) = heuristic from node n to goal (we use diagonal Manhattan + diagonal cost here)
% f(n) = g(n) + h(n) = total estimated cost

% Graph Construction with Diagonals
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

start = (start_pos(2)-1) * size(BW,1) + start_pos(1); % Convert (row, col) to node index
goal = (goal_pos(2)-1) * size(BW,1) + goal_pos(1); % Convert (row, col) to node index


% Display start & goal
plot_map(BW)
plot(start_pos(1), start_pos(2), 'sg', 'MarkerFaceColor', 'g') % Start (Green)
plot(goal_pos(1), goal_pos(2), 'sr', 'MarkerFaceColor', 'r')   % Goal (Red)

% ---------------------- A* ALGORITHM ----------------------
dist(start) = 0; % Start node cost is 0
act_node = start;

% Compute heuristic function for all nodes (Manhattan Distance)
h_score = inf * ones(size(BW,1) * size(BW,2), 1); %heuristic (estimated cost to the goal)
for i = 1:size(BW,2)
    for j = 1:size(BW,1)
        if BW(j,i) == 1  % If walkable
            node_index = (j-1) * size(BW,1) + i;
            dx = abs(goal_pos(1) - i);
            dy = abs(goal_pos(2) - j);
            h_score(node_index) = abs(goal_pos(1) - i) + abs(goal_pos(2) - j)+(sqrt(2)-2) * min(dx, dy);
        end
    end
end

% Initialize f_score = g_score + h_score
f_score(start) = h_score(start);

% Initialize open list
[~, con_nodes] = find(G(act_node,:) > 0);
nodelist(con_nodes,1) = 1;
nodelist(act_node,1) = 0;

% Initialize variables for tracking analyzed nodes and sequence
total_nodes_analyzed = 0;
actual_nodes_sequence = [];

while any(nodelist(:,1) == 1) && act_node ~= goal
    i_con = length(con_nodes);
    while i_con > 0
        new_cost = dist(act_node) + G(act_node, con_nodes(i_con)); % Update cost based on move cost
        if new_cost < dist(con_nodes(i_con))
            dist(con_nodes(i_con)) = new_cost; % Update distance
            prec(con_nodes(i_con)) = act_node; % Track predecessor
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
        if nodelist(con_nodes(i_con),1) ~= 0
            nodelist(con_nodes(i_con),1) = 1;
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


% %%
% clear all
% close all
% clc
% 
% % map_rgb = imread('map_1_resized.png');  % Load the map
% % start_pos = [5,1]; % Start position (row, column)
% % goal_pos = [25,30]; % Goal position (row, column)
% 
% % map_rgb = imread('map_2_resized.png');  % Load the map
% % start_pos = [3,1]; % Start position (row, column)
% % goal_pos = [21,24]; % Goal position (row, column)
% 
% % map_rgb = imread('map_3_resized.png');  % Load the map
% % start_pos = [15,7]; % Start position (row, column)
% % goal_pos = [30,25]; % Goal position (row, column)
% 
% map_rgb = imread('map_4_resized.png');  % Load the map
% start_pos = [1,1]; % Start position (row, column)
% goal_pos = [20,18]; % Goal position (row, column)
% 
% % start = (start_pos(2)-1) * num_rows + start_pos(1);
% % goal = (goal_pos(2)-1) * num_rows + goal_pos(1);
% 
% BW = im2bw(map_rgb, 0.95);
% 
% % Grid size
% [num_rows, num_cols] = size(BW);
% num_nodes = num_rows * num_cols;
% 
% start = (start_pos(2)-1) * num_cols + start_pos(1);
% goal = (goal_pos(2)-1) * num_cols + goal_pos(1);
% 
% % Initialize Graph adjacency matrix
% G = -1 * ones(num_nodes); % Graph (adjacency matrix)
% dist = inf * ones(num_nodes, 1);      % Distance (cost-to-arrival)
% f_score = inf * ones(num_nodes, 1);   % A* total estimated cost
% prec = inf * ones(num_nodes, 1);      % Predecessor array
% nodelist = -1 * ones(num_nodes, 1);   % Nodes to visit
% 
% % Graph Construction with Diagonals
% for i = 1:size(BW,1)
%     for j = 1:size(BW,2)
%         if BW(i,j) == 1  % If the cell is free (walkable)
%             % Assign the node to itself (distance 0)
%             G((i-1)*size(BW,2)+j,(i-1)*size(BW,2)+j)=0;
% 
%             % 4 Cardinal Directions (distance = 1)
%             if i+1 <= size(BW,1) && BW(i+1,j) == 1  % Move DOWN
%                 G((i-1) * size(BW,2) + j, (i+1-1) * size(BW,2) + j) = 1;
%             end
%             if i-1 > 0 && BW(i-1,j) == 1  % Move UP
%                 G((i-1) * size(BW,2) + j, (i-1-1) * size(BW,2) + j) = 1;
%             end
%             if j+1 <= size(BW,2) && BW(i,j+1) == 1  % Move RIGHT
%                 G((i-1) * size(BW,2) + j, (i-1) * size(BW,2) + j+1) = 1;
%             end
%             if j-1 > 0 && BW(i,j-1) == 1  % Move LEFT
%                 G((i-1) * size(BW,2) + j, (i-1) * size(BW,2) + j-1) = 1;
%             end
% 
%             % 4 Diagonal Directions (distance = sqrt(2))
%             if i+1 <= size(BW,1) && j+1 <= size(BW,2) && BW(i+1,j+1) == 1  % Move DOWN-RIGHT
%                 G((i-1) * size(BW,2) + j, (i+1-1) * size(BW,2) + j+1) = sqrt(2);
%             end
%             if i+1 <= size(BW,1) && j-1 > 0 && BW(i+1,j-1) == 1  % Move DOWN-LEFT
%                 G((i-1) * size(BW,2) + j, (i+1-1) * size(BW,2) + j-1) = sqrt(2);
%             end
%             if i-1 > 0 && j+1 <= size(BW,2) && BW(i-1,j+1) == 1  % Move UP-RIGHT
%                 G((i-1) * size(BW,2) + j, (i-1-1) * size(BW,2) + j+1) = sqrt(2);
%             end
%             if i-1 > 0 && j-1 > 0 && BW(i-1,j-1) == 1  % Move UP-LEFT
%                 G((i-1) * size(BW,2) + j, (i-1-1) * size(BW,2) + j-1) = sqrt(2);
%             end
%         end
%     end
% end
% 
% % Display the map with start and goal points
% plot_map(BW)
% plot(start_pos(1), start_pos(2), 'sg', 'MarkerFaceColor', 'g') % Green start
% plot(goal_pos(1), goal_pos(2), 'sr', 'MarkerFaceColor', 'r') % Red goal
% 
% 
% % ---------------------- A* ALGORITHM ----------------------
% dist(start) = 0; % Start node cost is 0
% act_node = start;
% 
% % Initialize variables for tracking analyzed nodes and sequence
% total_nodes_analyzed = 0;
% actual_nodes_sequence = [];
% 
% % Compute heuristic function for all nodes (Manhattan Distance)
% h_score = inf * ones(size(BW,1) * size(BW,2), 1);
% for i = 1:size(BW,1)
%     for j = 1:size(BW,2)
%         if BW(i,j) == 1  % If walkable
%             node_index = (i-1) * size(BW,2) + j;
%             dddx = abs(goal_pos(1) - i);
%             dddy = abs(goal_pos(2) - j);
%             h_score(node_index) = abs(goal_pos(1) - i) + abs(goal_pos(2) - j)+(sqrt(2)-2) * min(dddx, dddy);         
%         end
%     end
% end
% 
% % Initialize f_score = g_score + h_score
% f_score(start) = h_score(start);
% 
% % Initialize open list
% [~, con_nodes] = find(G(act_node,:) > 0);
% nodelist(con_nodes,1) = 1;
% nodelist(act_node,1) = 0;
% 
% while any(nodelist(:,1) == 1) && act_node ~= goal
%     i_con = length(con_nodes);
%     while i_con > 0
%         new_cost = dist(act_node) + G(act_node, con_nodes(i_con)); % Update cost based on move cost
%         if new_cost < dist(con_nodes(i_con))
%             dist(con_nodes(i_con)) = new_cost; % Update distance
%             prec(con_nodes(i_con)) = act_node; % Track predecessor
%             f_score(con_nodes(i_con)) = dist(con_nodes(i_con)) + h_score(con_nodes(i_con)); % Update A* cost
%         end
%         i_con = i_con - 1;
%     end
%     % Plot progress
%     plot_runtime(act_node, BW)
% 
%     % Select next node with lowest f_score
%     min_f = min(f_score(nodelist(:,1) == 1));
%     new_nodes = find(f_score == min_f);
%     tmp_i = 1;
%     while nodelist(new_nodes(tmp_i), 1) ~= 1
%         tmp_i = tmp_i + 1;
%     end
%     act_node = new_nodes(tmp_i);
%     nodelist(act_node,1) = 0;
%     [~, con_nodes] = find(G(act_node,:) > 0);
%     i_con = length(con_nodes);
%     while i_con > 0
%         if nodelist(con_nodes(i_con),1) ~= 0
%             nodelist(con_nodes(i_con),1) = 1;
%         end
%         i_con = i_con - 1;
%     end
%      % Update total nodes analyzed and sequence
%     total_nodes_analyzed = total_nodes_analyzed + 1;
%     actual_nodes_sequence = [actual_nodes_sequence; act_node];
% end
% 
% %%% shortest path
% if dist(goal)<inf
%     sol_id=goal;
%     path=[];
%     while(sol_id~=start)
%         path=[sol_id path];
%         sol_id=prec(sol_id);
%     end
%     path=[sol_id path];
%     %%% plot shortest path
%     for i=1:length(path)
%         dr_i=0;
%         dr_j=path(i);
%         while size(BW,2)<dr_j
%             dr_i=dr_i+1;
%             dr_j=dr_j-size(BW,2);
%         end
%         dr_i=(dr_i)+1;
%         % plot(dr_j,dr_i,'or','MarkerFaceColor','r');
%     end
% else
%     disp('no solution found')
%     path = [];
% end
% 
% Path = path;
% 
% % ---------------------- BACKTRACK SHORTEST PATH ----------------------
% if dist(goal) < inf
%     sol_id = goal;
%     path = [];
%     while sol_id ~= start
%         path = [sol_id path];
%         sol_id = prec(sol_id);
%     end
%     path = [sol_id path];
% 
%     % Plot shortest path
%     for i = 1:length(path)
%         dr_i = 0;
%         dr_j = path(i);
%         while size(BW,1) < dr_j
%             dr_i = dr_i + 1;
%             dr_j = dr_j - size(BW,1);
%         end
%         dr_i = dr_i + 1;
%         plot(dr_j, dr_i, 'or', 'MarkerFaceColor', 'r');
%     end
%     title('shortest path');
% else
%     disp('No solution found')
% end
% 
% % Display total number of nodes analyzed
% disp(['Total number of nodes analyzed: ', num2str(total_nodes_analyzed)]);
% 
% % Plot the sequence of actual nodes computed
% plot_map(BW);
% hold on;
% for i = 1:length(actual_nodes_sequence)
%     index = actual_nodes_sequence(i);
%     row = mod(index - 1, size(BW,1)) + 1;
%     col = floor((index - 1) / size(BW,1)) + 1;
%     plot(row, col, 'ob', 'MarkerFaceColor', 'b');
% end
% title('Sequence of Actual Nodes Computed');
% hold off;
