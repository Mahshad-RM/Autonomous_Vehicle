clear; clc ; 
resolution = 0.05; %each pixel = 0.05 meters
OriginOffeset = [-10 -10];
bs = 5; % each 5×5 block of original pixels becomes 1 pixel in the reduced map
RES = resolution*bs; % after downsampling each pixel in the reduced map = 0.25 meters
m = 25;
n = 25;

% Initialize start and goal positions
start_pos = [8,8]/RES; % start in meters/convert into reduced map grid coordinates
goal_pos = [13,6]/RES;
LocalPathUpdateFrequency = 5;
%% Read Map
img = imread('SDNT_MAP.pgm'); % Read PGM file
figure(3); clf;
imshow(img, 'InitialMagnification','fit'); hold on;
BW = im2bw(img, 0.5);  % Convert image to binary (threshold = 0.95)
BW = thickenner(BW, 2);
% BW = flipud(BW);
% BW = fliplr(BW);

% Compute the mean of each block
reducedMatrix = blockproc(BW, [bs, bs], @(block) mean(block.data(:)));

% Display the reduced matrix
reducedMatrix(reducedMatrix<=0.85) = 0;
reducedMatrix(reducedMatrix>0.85) = 1;
figure(5); clf;
imshow(reducedMatrix)

%% Init Project
% Global Map
figure(2); clf;
imagesc(BW);
colormap(gray);
imshow(BW, 'InitialMagnification','fit'); hold on;
plot(start_pos(1)*bs, start_pos(2)*bs, 'co','MarkerSize',10,'MarkerFaceColor','c');
plot(goal_pos(1)*bs, goal_pos(2)*bs, 'ro','MarkerSize',10,'MarkerFaceColor','r');
title('Global path plotted over the binary occupancy map ');
% axis on
% grid on

%% Global Path Generation 
GlobalPath = Astar(reducedMatrix, start_pos, goal_pos);
plot_path(GlobalPath, reducedMatrix, bs);
% figure(1); clf;
% plot_map(reducedMatrix)
% plot_path(GlobalPath, reducedMatrix, 1);
% hold on
% plot(start_pos(1), start_pos(2), 'go','MarkerSize',10,'MarkerFaceColor','g');
% plot(goal_pos(1), goal_pos(2), 'bo','MarkerSize',10,'MarkerFaceColor','r');

%% Local Path Generation
inside_index = zeros(size(GlobalPath));
inside_index(1:2) = 1;
[row, col] = ind2mat(size(reducedMatrix), GlobalPath(1));
disp(['[row, col] of Start Point  : ', num2str(row), ' , ' , num2str(col)]);
current_pos = [col, row];
LocalMap = zeros(2*m+1,2*n+1);
AugmentedGlobalMap = zeros(size(BW) + size(LocalMap));
AugmentedGlobalMap(m+1:m+size(BW,1),n+1:n+size(BW,2)) = BW;
LocalMap = BW(row*bs-m : row*bs+m, col*bs-n : col*bs+n);
% figure(7); clf;
% imagesc(BW);
% colormap(gray);
% hold on;
figure(44); clf;
imshow(AugmentedGlobalMap, 'InitialMagnification','fit')
title('Augmented Global Map')
figure(4); clf;
imshow(AugmentedGlobalMap, 'InitialMagnification','fit'); hold on;
BWcurrent_pos = fliplr(current_pos)*bs; %gives the true pixel position of the robot on the global binary map
LocalPosCenter = [m + 1, n + 1];
GlobalPathXY = path2XY(reducedMatrix, GlobalPath); % converts the list of linear indices in GlobalPath into (row, col) coordinates
plot_path(GlobalPath+ceil(((size(reducedMatrix,2)+1) *  m ) / bs), reducedMatrix, bs); % ceil((prod(size(reducedMatrix))+size(reducedMatrix,1))/10)
j = 1;
current_pos_index = 1;
while ~prod(current_pos == goal_pos) %eturns 1until the robot reaches the goal
    i = find(inside_index == 0, 1); % Find the next unvisited index on the global path
    [~,current_pos_index] = min(vecnorm(GlobalPathXY - fliplr(current_pos), 2, 2)); %Which point in the global path is the closest to the robot's current position
    if prod(inside_index) ==1
        i = length(inside_index)+1;
    end
    while inside_index(i-1) && (i<=length(inside_index))
        [row, col] = ind2mat(size(reducedMatrix), GlobalPath(i));
        inside_index(i) = (reducedMatrix(row, col)) * prod(abs([col, row] - current_pos) * bs < [n, m]); %If the cell is free AND ites inside the local window, then set to 1
        i = i + 1;
    end
    i = i - 1;
    if i < length(inside_index) - 1 %still some distance from goal
        while  i > current_pos_index
            i = i - 1;
            [row, col] = ind2mat(size(reducedMatrix), GlobalPath(i));
            LocalTarget = ([col, row] - current_pos) * bs + LocalPosCenter; %Compute the Exact Target in the Local Map
            LocalPath = Astar(LocalMap, (LocalPosCenter), (LocalTarget));
            if (length(LocalPath) > 1)
                break;
            end
        end
    else   % Near the end of the path
        i = length(inside_index)+1;
        while  i > current_pos_index
            i = i - 1;
            [row, col] = ind2mat(size(reducedMatrix), GlobalPath(i));
            LocalTarget = ([col, row] - current_pos) * bs + LocalPosCenter;
            LocalTarget = round((LocalTarget + LocalPosCenter)/2); %averages the robot s position and the target to get a midpoint.
            LocalPath = Astar(LocalMap, (LocalPosCenter), (LocalTarget));
            if (length(LocalPath) > 1)
                break;
            end
        end
        % [row, col] = ind2mat(size(reducedMatrix), GlobalPath(end));
        % LocalTarget = ([col, row] - current_pos) * bs + LocalPosCenter;
        % LocalTarget = round((LocalTarget + LocalPosCenter)/2);
        % i = length(inside_index);
        pause(0.02)
    end
    k = 0;
    while ((length(LocalPath) < 2) && (k<5))
        k = k + 1;
        LocalTarget = round((LocalTarget + LocalPosCenter)/2);
        LocalPath = Astar(LocalMap, (LocalPosCenter), (LocalTarget));
    end
    % if k == 5
    %     continue;
    % end
    LocalPathXY = path2XY(LocalMap, LocalPath);
    %% Visualizing Local Map 
    % figure(6); clf;
    % plot_map(LocalMap)
    % plot_path(LocalPath, LocalMap, 1);
    % hold on
    % plot(LocalPosCenter(1), LocalPosCenter(2), 'go','MarkerSize',10,'MarkerFaceColor','g');
    % plot(LocalTarget(1), LocalTarget(2), 'bo','MarkerSize',10,'MarkerFaceColor','r');
    
    % figure(5); clf;
    % imagesc(LocalMap);
    % colormap(gray)
    % hold on;
    % if exist('sp', 'var')
    %     delete(sp); delete(ep); delete(path_on_local_map);
    % end
    % sp = plot(LocalPosCenter(1), LocalPosCenter(2), 'go','MarkerSize',10,'MarkerFaceColor','g');
    % ep = plot(LocalTarget(1), LocalTarget(2), 'bo','MarkerSize',10,'MarkerFaceColor','r');
    % path_on_local_map = plot(LocalPathXY(:,2), LocalPathXY(:,1), 'Color', 'b', 'LineWidth', 2);
    
    figure(4); hold on;
    if exist('gsp', 'var')
        delete(gsp); delete(gep); delete(path_on_global_map); delete(LocalMapBoundary);
    end
    gsp = plot(n+BWcurrent_pos(2), m+BWcurrent_pos(1), 'go','MarkerSize',10,'MarkerFaceColor','g');
    gep = plot(n+bs*GlobalPathXY(i,2), m+bs*GlobalPathXY(i,1), 'bo','MarkerSize',10,'MarkerFaceColor','r');
    path_on_global_map = plot(n+BWcurrent_pos(2)+LocalPathXY(:,2)-LocalPosCenter(2), n+BWcurrent_pos(1)+LocalPathXY(:,1)-LocalPosCenter(1), 'Color', 'g', 'LineWidth', 2);
    % Plot the square boundary
    LocalMapBoundary = rectangle('Position', [n+BWcurrent_pos(2) - n, m+BWcurrent_pos(1) - m, 2*n+1, 2*m+1], ...
    'EdgeColor', 'b', 'LineWidth', 2);
    %% Move Robot
    if size(LocalPathXY,1) == 1
        disp('Loop Breaked!')
        break;
    end
    % if mod(j, 3) == 0
    % % if mod(j, LocalPathUpdateFrequency) == 0
    %     j = 1;
    % end
    % j = j + 1;
    theta = 0;
    [v, E] = sim_controller(LocalPathXY(2,:), LocalPosCenter);
    % [v , w]
    BWcurrent_pos = LocalPathXY(2,:)-LocalPosCenter + BWcurrent_pos;
    LocalMap = AugmentedGlobalMap(BWcurrent_pos(1) : BWcurrent_pos(1)+2*m, BWcurrent_pos(2) : BWcurrent_pos(2)+2*n); %robot extracts a (2m+1) × (2n+1) window centered around its new BWcurrent_pos
    current_pos = fliplr(round(BWcurrent_pos/bs));
end
disp('End Loop.')
disp('Goal Reached!')
