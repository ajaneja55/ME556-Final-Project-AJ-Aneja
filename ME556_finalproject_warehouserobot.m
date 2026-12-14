%% A* Path Planning and Replanning with LQR Trajectory Tracking
%  Mobile warehouse robot in a changing environment
%  ME556 Final Project - AJ Aneja

% clear old workspace variables along with command window and close all figures
clear; clc; close all;

% For repeatable measurement noise simulation, fix random number generator seed
% script is run again
rng(1);
% exist checks whether the output folder already exists and mkdir creates it only if needed.
if ~exist('results', 'dir'), mkdir('results'); end


%% 1) Parameters

% The robot state is updated every 0.05 seconds. The same interval is used to sample the reference.
param.dt = 0.05; % time step [s]
% Limit the simulation duration to prevent infinite runs if the robot cannot find the goal.
param.tMax = 120; % max simulation time [s]

% Approximate the robot footprint as a circle, obstacles must remain outside of this hitbox.
param.robotRadius = 0.30; % [m]
% Velocity limit, a negative velocity represents reversing.
param.vMax = 1.0; % [m/s]
% Angular velocity limit to represent a finite turning capability.
param.wMax = 1.5; % turn rate limit [rad/s]
% If the heading error exceeds 45 degrees, stop and rotate before continuing to track the path.
param.turnInPlaceAngle = pi/4; % [rad]

% Represent the continuous warehouse using nodes spaced. 0.25 m spacing was chosen, a smaller number would have a finer grid.
param.gridRes = 0.25; % A* grid resolution [m]

% Inflate obstacles as a buffer for tracking error and measurement uncertainty.
param.safetyMargin = 0.25; % [m]
param.smoothIters = 100; % path smoothing iterations
param.smoothData = 0.1; % pull toward A* waypoints
% Weighting the correction toward neighboring waypoints to reduce sharp corners
param.smoothWeight = 0.3;
% Nominal forward velocity to convert the geometric path into a timed reference
param.vRef = 0.6; % [m/s]

% Detecting a new obstacle when its nearest edge is within 3 m distance of the robot's center.
param.sensorRange = 3.0; % [m]

param.sensorNoise = 0.05; % sensornoise stdeviation [m]
% If the robot is within 0.15 m it has reached the goal
param.goalTol = 0.15; % [m]

% LQR weights
% Q penalizes x, y and heading errors;
param.Q  = diag([10 10 2]);  % state error [x y theta]
% R penalizes deviations from the nominal linear and angular velocity commands.
param.R  = diag([1 0.5]);  % control effort [v w]
% P1 is the terminal state-error weight used to start the backward Riccati calculation.
param.P1 = diag([10 10 2]);  % terminal cost


%% 2) Warehouse map
% Store the horizontal extent of the rectangular warehouse in meters.
%Obstacles are circles [x y r].
world.width = 20; % [m]
% Warehouse height
world.height = 12; % [m]
% Starting position of robot center [x y]
world.start = [1.5 1.5];  % [m]
% Initial heading
world.startHeading = 0;  % [rad]
% Goal position [x y]
world.goal = [18.5 10.5];  % [m]

% Static shelves, there positions would be known and mapped by the overhead camera
% I am representing each shelf using overlapping circles rather than a complicated rectangular collision model
shelfRadius  = 0.3;
% circle spacing less than the diameter so the shelf has no gaps
shelfSpacing = 0.5;
% y coordinates of the three shelf rows
shelfRowsY = [3 6 9];
% x limits of each shelf segment, leaving an aisle in the middle
shelfSegX = [3 8.5; 11.5 17];        % two racks per row with a cross aisle between

% Empty obstacle matrix where each row added below will contain [x, y, radius]
world.staticObs = [];
% Repeat the shelf construction at each of the three y coordinates
for y = shelfRowsY
    % size(matrix,1) returns the number of rows, so this loop visits both shelf segments
    for s = 1:size(shelfSegX, 1)
        % The colon operator generates equally spaced x coordinates and the row is transposed into a column.
        xs = (shelfSegX(s,1):shelfSpacing:shelfSegX(s,2))';
        % Append a row per circle. ones(size(xs)) creates matching columns for the common y coordinate and radius.
        world.staticObs = [world.staticObs; xs, y*ones(size(xs)), shelfRadius*ones(size(xs))];
    end
end

% Adding obstacles that appear during the mission [x y radius time of appearance]
world.newObs = [10.0 6.0 0.8 5;  % say if a pallet was placed in the center
                18.6 6.0 0.8 15]; % a cart is placed or a pigeon appeared and claimed this spot

%% 3) Run simulations (with and without replanning)
simReplan = runSimulation(world, param, true);
% Compare against the same simulation without replanning
simNoReplan = runSimulation(world, param, false);


%% 4) Performance metrics
% Calculate performance metrics for both runs.
metrics = [computeMetrics(simReplan); computeMetrics(simNoReplan)];
% Display tabled results
disp(struct2table(metrics, 'RowNames', {'With replanning', 'Without replanning'}));


%% 5) Figure 1 - Initial A* plan
colShelf = [0.55 0.55 0.55]; % gray shelf
colNew = [0.85 0.20 0.20]; % red new obstacle
% different plan colors
colPlans = [0.00 0.45 0.74; 0.93 0.69 0.13; 0.49 0.18 0.56];
% Retrieves the first reference structure from the cell array of plans
plan0 = simReplan.plans{1};

figure('Name', 'Initial A* plan', 'Position', [50 50 900 560]);
drawMap(world, colShelf);
% Plot nodes explored by A*
h1 = plot(simReplan.closedNodes(:,1), simReplan.closedNodes(:,2), '.', 'Color', [0.7 0.85 1], 'MarkerSize', 6);
% Original A* waypoints before smoothing
h2 = plot(plan0.path(:,1), plan0.path(:,2), 'o-', 'Color', colPlans(1,:), 'MarkerSize', 3);
% smoothed reference path in black
h3 = plot(plan0.x, plan0.y, 'k-', 'LineWidth', 1.5);
% Starting position
h4 = plot(world.start(1), world.start(2), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
% Goal position
plot(world.goal(1), world.goal(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g');
legend([h1 h2 h3 h4], {'A* explored nodes', 'A* waypoints', 'Smoothed reference', 'Start / goal'}, ...
       'Location', 'southoutside', 'Orientation', 'horizontal');
title('Initial A* plan on the known warehouse map');
% Save figure
print(gcf, 'results/fig1_initial_plan', '-dpng', '-r150');


%% 6) Figure 2 - Replanning around new obstacles
figure('Name', 'Replanning', 'Position', [50 50 900 560]);
drawMap(world, colShelf);
hNew  = drawObstacles(world.newObs(:,1:3), colNew);
nPlans = numel(simReplan.plans);
% Allocate handles for graphics objects
hPlan  = gobjects(1, nPlans);
labels = cell(1, nPlans);
for i = 1:nPlans
    % Plot each reference path with a different color.
    hPlan(i)  = plot(simReplan.plans{i}.x, simReplan.plans{i}.y, '--', 'Color', colPlans(i,:), 'LineWidth', 1.5);
    labels{i} = sprintf('Plan %d', i);
end
% Trajectory with replanning
hTraj   = plot(simReplan.x(:,1), simReplan.x(:,2), 'k-', 'LineWidth', 2);
% Trajectory without replanning
hNoRe   = plot(simNoReplan.x(:,1), simNoReplan.x(:,2), ':', 'Color', colNew, 'LineWidth', 1.5);
% Locations where replanning occurred.
hReplan = plot(simReplan.replanXY(:,1), simReplan.replanXY(:,2), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
% Sample angles from 0 to 2*pi to draw circles.
ang = linspace(0, 2*pi, 60);
for i = 1:size(simReplan.replanXY, 1)
    % Draw sensor range at each replanning location.
    plot(simReplan.replanXY(i,1) + param.sensorRange*cos(ang), ...
         simReplan.replanXY(i,2) + param.sensorRange*sin(ang), ':', 'Color', [0.4 0.4 0.4]);
end
% Starting position.
hSG = plot(world.start(1), world.start(2), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
% Goal position.
plot(world.goal(1), world.goal(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g');
legend([hNew hPlan hTraj hNoRe hReplan hSG], [{'New obstacles'}, labels, ...
       {'Robot (replanning)', 'Robot (no replanning)', 'Replan point', 'Start / goal'}], ...
       'Location', 'southoutside', 'NumColumns', 4);
title('A* replanning with LQR tracking');
% Save figure
print(gcf, 'results/fig2_replanning', '-dpng', '-r150');


%% 7) Figure 3 - Tracking error
figure('Name', 'Tracking error', 'Position', [50 50 800 500]);
subplot(2,1,1);
% Position error magnitude, hypot calculates sqrt(xError^2 + yError^2).
plot(simReplan.t, hypot(simReplan.err(:,1), simReplan.err(:,2)), 'b', 'LineWidth', 1.2); hold on;
% Replanning times
markTimes(simReplan.replanTimes);
ylabel('Position error [m]'); grid on;
title('LQR tracking error (vertical lines = replanning)');

subplot(2,1,2);
% Convert heading error to degrees for plotting.
plot(simReplan.t, rad2deg(simReplan.err(:,3)), 'b', 'LineWidth', 1.2); hold on;
yline( rad2deg(param.turnInPlaceAngle), 'k--');
yline(-rad2deg(param.turnInPlaceAngle), 'k--');
% Replanning times
markTimes(simReplan.replanTimes);
ylabel('Heading error [deg]'); xlabel('Time [s]'); grid on;
% Save figure
print(gcf, 'results/fig3_tracking_error', '-dpng', '-r150');


%% 8) Figure 4 - Control inputs
figure('Name', 'Control inputs', 'Position', [50 50 800 500]);
subplot(2,1,1);
% Compare reference and applied forward velocity
plot(simReplan.t, simReplan.uRef(:,1), 'k--', simReplan.t, simReplan.u(:,1), 'b', 'LineWidth', 1.2); hold on;
yline( param.vMax, 'r:');
yline(-param.vMax, 'r:');
markTimes(simReplan.replanTimes);
ylabel('v [m/s]'); legend('Reference', 'LQR command', 'Limit', 'Location', 'southeast'); grid on;
title('Control inputs');

subplot(2,1,2);
% Compare reference and applied angular velocity.
plot(simReplan.t, simReplan.uRef(:,2), 'k--', simReplan.t, simReplan.u(:,2), 'b', 'LineWidth', 1.2); hold on;
yline( param.wMax, 'r:');
yline(-param.wMax, 'r:');
markTimes(simReplan.replanTimes);
ylabel('\omega [rad/s]'); xlabel('Time [s]'); grid on;
% Save figure
print(gcf, 'results/fig4_control_inputs', '-dpng', '-r150');


%% 9) Figure 5 - Obstacle clearance
figure('Name', 'Clearance', 'Position', [50 50 800 350]);
% Clearance with replanning
plot(simReplan.t, simReplan.clear, 'k', 'LineWidth', 1.5); hold on;
% Clearance without replanning
plot(simNoReplan.t, simNoReplan.clear, ':', 'Color', colNew, 'LineWidth', 1.5);
yline(0, 'r-', 'LineWidth', 1);
markTimes(simReplan.replanTimes);
xlabel('Time [s]'); ylabel('Clearance [m]'); grid on;
legend('With replanning', 'Without replanning', 'Collision', 'Location', 'northeast');
title('Distance from robot edge to nearest obstacle');

print(gcf, 'results/fig5_clearance', '-dpng', '-r150');


%% 10) Figure 6 - Time-varying LQR gains 
K = simReplan.K0;
t = plan0.t;

figure('Name', 'LQR gains', 'Position', [50 50 800 450]);
subplot(2,1,1);
% First row gives gains for forward velocity and squeeze extracts the time history of each gain
plot(t, squeeze(K(1,1,:)), t, squeeze(K(1,2,:)), t, squeeze(K(1,3,:)), 'LineWidth', 1.2);
ylabel('Gains on v'); grid on;
legend('K_{v,x}', 'K_{v,y}', 'K_{v,\theta}', 'Location', 'eastoutside');
title('Time-varying LQR gains K(t) = R^{-1}B^TP(t) along the initial plan');

subplot(2,1,2);
% Second row gives gains for angular velocity
plot(t, squeeze(K(2,1,:)), t, squeeze(K(2,2,:)), t, squeeze(K(2,3,:)), 'LineWidth', 1.2);
ylabel('Gains on \omega'); xlabel('Time [s]'); grid on;
legend('K_{\omega,x}', 'K_{\omega,y}', 'K_{\omega,\theta}', 'Location', 'eastoutside');

print(gcf, 'results/fig6_lqr_gains', '-dpng', '-r150');


%% 11) Animation 
sim = simReplan;
% Keep every fourth simulation sample for the animation, giving 0.20 simulated seconds between regular frames.
frameStride = 4;  % simulation steps per frame
% The saved video plays 20 frames per second
fps = 20;
ang = linspace(0, 2*pi, 40);

video = VideoWriter('results/warehouse_robot.mp4', 'MPEG-4');
% Set playback frame rate
video.FrameRate = fps;
open(video);

gifFile = 'results/warehouse_robot.gif';

% Background
fig = figure('Name', 'Animation', 'Position', [50 50 900 560], 'Color', 'w');
drawMap(world, colShelf);
% Goal position.
plot(world.goal(1), world.goal(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g');

% Moving elements
% Preallocate graphics handles so the plotted objects can be updated.
hNewObs = gobjects(size(world.newObs, 1), 1);
% Loop through new obstacles
for i = 1:size(world.newObs, 1)
    % Grab obstacle data [x y r tAppear]
    obs = world.newObs(i,:);
    hNewObs(i) = patch(obs(1) + obs(3)*cos(ang), obs(2) + obs(3)*sin(ang), ...
                       colNew, 'EdgeColor', 'none', 'Visible', 'off'); % Red obstacles
end
% Empty graphics for the reference, trail, sensor and robot, updated each frame.
hPlanLine = plot(nan, nan, '--', 'Color', colPlans(1,:), 'LineWidth', 1.5);
hTrail    = plot(nan, nan, 'k-', 'LineWidth', 1.5);
hSensor   = plot(nan, nan, ':', 'Color', [0.4 0.4 0.4]);
hRobot    = patch(nan, nan, [0.2 0.6 1], 'EdgeColor', 'k');
hHead     = plot(nan, nan, 'k-', 'LineWidth', 2);
hTitle    = title('');

% Frames
% Visiting every fourth logged sample and explicitly include the last sample so the ending is shown
for step = unique([1:frameStride:numel(sim.t), numel(sim.t)])
    t = sim.t(step);
    x = sim.x(step,:);

    % How many replanning events have occurred by the current time? and add one cuz the initial plan is stored at index 1
    planIdx = 1 + sum(sim.replanTimes <= t);
    % Update coordinates of the existing line instead of drawing new each frame
    set(hPlanLine, 'XData', sim.plans{planIdx}.x, 'YData', sim.plans{planIdx}.y);

    % Loop through new obstacles
    for i = 1:size(world.newObs, 1)
        % Make obstacle appear on time
        if t >= world.newObs(i,4)
            set(hNewObs(i), 'Visible', 'on');
        end
    end

    % All recorded robot positions up to the current frame to show the traveled route.
    set(hTrail,  'XData', sim.x(1:step,1), 'YData', sim.x(1:step,2));
    % Translate sensorRange to the current robot center
    set(hSensor, 'XData', x(1) + param.sensorRange*cos(ang), 'YData', x(2) + param.sensorRange*sin(ang));
    % Robot radius footprint.
    set(hRobot,  'XData', x(1) + param.robotRadius*cos(ang), 'YData', x(2) + param.robotRadius*sin(ang));
    % Draw line from robot center to show heading.
    set(hHead,   'XData', x(1) + [0 param.robotRadius*cos(x(3))], ...
                 'YData', x(2) + [0 param.robotRadius*sin(x(3))]);

    status = sprintf('Following plan %d', planIdx);
    % Replanning message for two simulated seconds after any replanning event
    if any(t - sim.replanTimes >= 0 & t - sim.replanTimes < 2)
        status = 'New obstacle detected - replanning with A*';
    end
    % Update the title with the current simulation time and status
    set(hTitle, 'String', sprintf('t = %5.1f s   |   %s', t, status));
    drawnow;

    % Capture the current figure as an image for the animation
    frame = getframe(fig);
    % Append the captured frame to the MP4 file
    writeVideo(video, frame);
    % Convert RGB frame to an indexed image
    [img, cmap] = rgb2ind(frame2im(frame), 256);
    % Create the GIF on the first frame and the rest are appended to the same file
    if step == 1
        % Write the first frame with continuous looping and set the delay between frames
        imwrite(img, cmap, gifFile, 'gif', 'LoopCount', inf, 'DelayTime', 1/fps);
    else
        % Append another frame without replacing the existing GIF
        imwrite(img, cmap, gifFile, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
    end
end
close(video);


%% LOCAL FUNCTIONS

%% Simulation loop: sense, replan, LQR control, propagate dynamics
% Run the simulation with or without replanning and store the results
function sim = runSimulation(world, param, replanEnabled)
    % Initial state [x; y; theta]
    x = [world.start'; world.startHeading];
    % Only the static shelves are known initially
    knownObs = world.staticObs;
    % Keep track of which new obstacles have already been detected
    isDetected = false(size(world.newObs, 1), 1);

    % Build the occupancy grid using the known obstacles
    gridMap = buildOccupancyGrid(world, knownObs, param);
    % Initial A* path from start to goal
    [path, closedNodes] = aStar(gridMap, world.start, world.goal);
    % Convert waypoints into a timed reference for LQR tracking
    ref = pathToTrajectory(path, world.start, param);
    % Calculate time-varying LQR gains along the reference
    K = lqrGains(ref, param);
    % Reference index which is independent of simulation step
    k = 1;

    % Store plans in a cell array since each plan can have a different length.
    sim.plans{1} = ref;
    sim.closedNodes = closedNodes;
    sim.K0 = K;
    sim.replanTimes = [];
    sim.replanXY = [];

    % Preallocate simulation logs
    nSteps = round(param.tMax / param.dt);
    sim.t = zeros(nSteps, 1);
    sim.x = zeros(nSteps, 3);
    sim.xRef = zeros(nSteps, 3);
    sim.u  = zeros(nSteps, 2);
    sim.uRef = zeros(nSteps, 2);
    sim.err = zeros(nSteps, 3);
    sim.clear = zeros(nSteps, 1);
    sim.reachedGoal = false;

    for step = 1:nSteps
        t = (step - 1) * param.dt;

        [knownObs, isDetected, newDetection] = senseObstacles(x, t, world, knownObs, isDetected, param);

        % Replan with A* if a newly detected obstacle blocks the remaining reference
        if replanEnabled && newDetection && isPathBlocked(ref, k, knownObs, param)
            gridMap = buildOccupancyGrid(world, knownObs, param);
            % Replan from the current robot position rather than the original start
            path = aStar(gridMap, x(1:2)', world.goal);
            ref  = pathToTrajectory(path, x(1:2)', param);
            % Recalculate LQR gains since the reference trajectory has changed
            K = lqrGains(ref, param);
            % Restart the reference index for the new plan
            k = 1;

            % Store new plan and replanning location and time
            sim.plans{end+1} = ref;
            sim.replanTimes(end+1) = t;
            sim.replanXY(end+1,:)  = x(1:2)';
        end

        % Hold the last reference position once the trajectory ends
        kRef = min(k, numel(ref.t));
        xRef = [ref.x(kRef); ref.y(kRef); ref.theta(kRef)];
        uRef = [ref.v(kRef); ref.w(kRef)];
        % Set reference velocities to zero after the trajectory ends
        if k > numel(ref.t)
            uRef = [0; 0];
        end

        %Tracking error
        e = x - xRef;
        % Wrap heading error to [-pi, pi] forr shortest angular difference
        e(3) = atan2(sin(e(3)), cos(e(3)));


        isTurning = abs(e(3)) > param.turnInPlaceAngle;
        % Large heading errors make linear approximation less reliable, rotate before tracking
        if isTurning
            % No forward velocity, turn opposite to the heading error
            u = [0; -param.wMax * sign(e(3))];
        else
            % LQR feedback correction to the nominal input u = uRef - K*e.
            u = uRef - K(:,:,kRef) * e;
        end
        % Saturate both inputs to their respective velocity limits
        u(1) = max(min(u(1), param.vMax), -param.vMax);
        u(2) = max(min(u(2), param.wMax), -param.wMax);

        %Log simulation data
        sim.t(step)      = t;
        sim.x(step,:)    = x';
        sim.xRef(step,:) = xRef';
        sim.u(step,:)    = u';
        sim.uRef(step,:) = uRef';
        sim.err(step,:)  = e';
        % Clearance uses the true obstacle positions rather than the noisy measurements
        sim.clear(step)  = obstacleClearance(x, t, world, param);

        % State derivative estimate at the start of the time step
        k1 = robotDynamics(x, u);  
        k2 = robotDynamics(x + 0.5*param.dt*k1, u);  % Midpoint derivative using k1.
        % Recalculate midpoint derivative using k2.
        k3 = robotDynamics(x + 0.5*param.dt*k2, u);
        % Estimate derivative at the end of the time step
        k4 = robotDynamics(x + param.dt*k3, u);
        x  = x + param.dt/6 * (k1 + 2*k2 + 2*k3 + k4); % Weighted average of the four slopes to update the state
        if ~isTurning
            k = k + 1;  % reference waits while the robot turns in place
        end

        % Stop at  goal or if collision
        % Check if the robot center is within the goal tolerance
        if hypot(x(1) - world.goal(1), x(2) - world.goal(2)) < param.goalTol
            sim.reachedGoal = true;
            break
        end
        % Negative clearance is a collision
        if sim.clear(step) < 0
            break
        end
    end

    % Trim unused rows of the simulation logs
    sim.t     = sim.t(1:step);
    sim.x     = sim.x(1:step,:);
    sim.xRef  = sim.xRef(1:step,:);
    sim.u     = sim.u(1:step,:);
    sim.uRef  = sim.uRef(1:step,:);
    sim.err   = sim.err(1:step,:);
    sim.clear = sim.clear(1:step);
end


%% Occupancy grid
% Discretize the warehouse into free and occupied nodes
function gridMap = buildOccupancyGrid(world, obstacles, param)
    gridMap.x = 0:param.gridRes:world.width;
    gridMap.y = 0:param.gridRes:world.height;
    % Each pair X(r,c), Y(r,c) gives the coordinates of a grid node
    [X, Y] = meshgrid(gridMap.x, gridMap.y);
    % Inflate obstacles by the robot radius and safety margin so the robot can be treated as a point
    inflation = param.robotRadius + param.safetyMargin;

    % Nodes within the inflation distance of any wall are occupied
    gridMap.occupied = X < inflation | X > world.width  - inflation | ...
                       Y < inflation | Y > world.height - inflation;


    for i = 1:size(obstacles, 1)
        % Distance from each grid node to the obstacle center
        dist = hypot(X - obstacles(i,1), Y - obstacles(i,2));
        % Nodes inside the inflated obstacle are occupied, previously occupied nodes are retained
        gridMap.occupied = gridMap.occupied | dist < obstacles(i,3) + inflation;
    end
end


%% A* search 
% Search grid for the shortest path between start and goal.
function [path, closedNodes] = aStar(gridMap, startXY, goalXY)

    % Grid dimensions for converting between rows and column and linear node indices.
    [nRows, nCols] = size(gridMap.occupied);
    nNodes = nRows * nCols;
    [X, Y] = meshgrid(gridMap.x, gridMap.y);

    % Snap start and goal to their nearest free grid nodes.
    s = nearestFreeNode(gridMap, X, Y, startXY);
    g = nearestFreeNode(gridMap, X, Y, goalXY);

    % Euclidean distance to the goal
    h = @(n) hypot(X(n) - X(g), Y(n) - Y(g));  % optimistic cost togo

    % Eight possible moves including diagonals.
    moves = [-1 -1; -1 0; -1 1; 0 -1; 0 1; 1 -1; 1 0; 1 1];
    gridRes = gridMap.x(2) - gridMap.x(1);
    % Horizontal and vertical moves cost gridRes, diagonal moves cost sqrt(2)*gridRes.
    moveCost = gridRes * hypot(moves(:,1), moves(:,2));

    % Initialize A* costs
    % gcost is the distance traveled from the start. Inf until a route to the node is found
    gcost    = inf(nNodes, 1);
    % f = gcost + h, estimated total distance from start to goal through the node
    f        = inf(nNodes, 1);
    % nNodes+1 is an invalid node index used to indicate no parent has been assigned
    parent   = (nNodes + 1) * ones(nNodes, 1);
    % Closed nodes have already been expanded
    isClosed = false(nNodes, 1);

    % At the start gcost = 0, so f is just the heuristic
    gcost(s) = 0;
    f(s)     = h(s);
    % Open list contains discovered nodes that have not been expanded
    open     = s;

    % Search
    while ~isempty(open)
        % Expand the node with the lowest f cost and move it from the open to the closed list
        current = open(1);
        open(1) = [];
        isClosed(current) = true;

        % Once goal selected, trace the parent nodes back to the start
        if current == g
            path        = reconstructPath(parent, current, X, Y, nNodes);
            % Coordinates of explored nodes for visualization
            closedNodes = [X(isClosed) Y(isClosed)];
            return
        end

        % Convert the current node index to grid row and column
        [r, c] = ind2sub([nRows nCols], current);
        % Check all neighboring nodes.
        for m = 1:size(moves, 1)
            rN = r + moves(m,1);
            cN = c + moves(m,2);
            % skip neighbors outside the grid
            if rN < 1 || rN > nRows || cN < 1 || cN > nCols, continue; end
            % convert row and column back to a linear node index
            n = sub2ind([nRows nCols], rN, cN);
            if isClosed(n) || gridMap.occupied(n), continue; end % Skip occupied or previously expanded nodes

            % Cost of reaching the neighbor through the current node
            gTent = gcost(current) + moveCost(m);
            % If this route is shorter than the previous one, update its cost and parent
            if gTent < gcost(n)
                gcost(n)  = gTent;
                % Add the heuristic to get the estimated total cost through this neighbor
                f(n)      = gcost(n) + h(n);
                parent(n) = current;
                % Add the neighbor to the open list if it is not already there
                if ~any(open == n)
                    open(end+1) = n;
                end
                % Sort the open list by f so the lowest estimated total cost is expanded next
                [~, order] = sort(f(open));
                open = open(order);
            end
        end
    end

    % Empty path if all reachable nodes have been explored without finding the goal
    path        = [];
    closedNodes = [X(isClosed) Y(isClosed)];
    warning('aStar: no path exists');
end


%% A*, follow parents from goal back to start
function path = reconstructPath(parent, current, X, Y, nNodes)
    nodes = current;
    % Follow parents until the start node is reached.
    while parent(nodes(1)) ~= nNodes + 1
        % Insert each parent at the front to get the path in start to goal order
        nodes = [parent(nodes(1)); nodes];
    end
    % Convert node indices to [x y] waypoints
    path = [X(nodes) Y(nodes)];
end


%% A*, closest free node to a point 
function n = nearestFreeNode(gridMap, X, Y, xy)
    % Distance from the given position to each grid node
    dist = hypot(X - xy(1), Y - xy(2));
    % Set occupied node distances to inf so only free nodes are considered
    dist(gridMap.occupied) = inf;
    % Index of the closest free node
    [~, n] = min(dist(:));
end


%% A* waypoints
% Convert A* waypoints into a smooth reference sampled at dt
function ref = pathToTrajectory(path, startXY, param)
    % Replace the first grid waypoint with the actual robot position
    path = [startXY; path(2:end,:)];

    % Smooth the path while retaining the original waypoints for the data correction
    smoothPath = path;
    for iter = 1:param.smoothIters
        % Adjust interior waypoints so the start and goal remain fixed
        for i = 2:size(path,1) - 1
            % First correction pulls toward the original A* waypoint, second pulls toward the average of its neighbors to reduce sharp corners.
            smoothPath(i,:) = smoothPath(i,:) ...
                + param.smoothData   * (path(i,:) - smoothPath(i,:)) ...
                + param.smoothWeight * (smoothPath(i-1,:) + smoothPath(i+1,:) - 2*smoothPath(i,:));
        end
    end

    % Cumulative distance along the smoothed waypoints using the Euclidean distance between consecutive points
    arcLength = [0; cumsum(hypot(diff(smoothPath(:,1)), diff(smoothPath(:,2))))];
    % Sample along the path at vRef*dt spacing and include the endpoint without duplicates
    sQuery = unique([0:param.vRef*param.dt:arcLength(end), arcLength(end)]');

    % Cubic spline interpolation of x and y as functions of distance along the path
    ref.x = interp1(arcLength, smoothPath(:,1), sQuery, 'spline');
    ref.y = interp1(arcLength, smoothPath(:,2), sQuery, 'spline');
    % Time stamps at dt intervals
    ref.t = (0:numel(sQuery)-1)' * param.dt;

    % Heading = direction of the path tangent. Unwrap prevents jumps of 2*pi between samples
    ref.theta = unwrap(atan2(gradient(ref.y), gradient(ref.x)));
    % Nominal forward velocity
    ref.v = param.vRef * ones(size(ref.t));
    % Angular velocity from the numerical derivative of heading
    ref.w = gradient(ref.theta) / param.dt;
    % Original A* waypoints for comparison
    ref.path = path;
end


%% Time-varying LQR gains
% Solve continuous Riccati equation backward in time: Pdot + PA + A'P - PBR^-1B'P + Q = 0, P(T) = P1
function K = lqrGains(ref, param)
    N = numel(ref.t);
    % 2x3 gain matrix at each reference sample, mapping three state errors to two input corrections
    K = zeros(2, 3, N);
    % Start at the terminal cost P1
    P = param.P1;

    % Integrate backward since boundary condition is at the end of the trajectory
    for k = N:-1:1
        % Linearize robot dynamics at the reference heading and forward velocity
        [A, B] = linearizeRobot(ref.theta(k), ref.v(k));
        K(:,:,k) = param.R \ (B' * P);
        % Riccati derivative
        % PA + A'P accounts for the dynamics
        % PBR^-1B'P for control authority and Q for state error
        Pdot = -(P*A + A'*P - P*B*(param.R \ B')*P + param.Q);
        % Backward integration using Euler with a negative time step
        P = P - Pdot * param.dt;
    end
end


%% Linearization about reference
function [A, B] = linearizeRobot(theta, v)
    % A = df/dx. Only heading affects the position derivatives
    A = [0 0 -v*sin(theta);
         0 0  v*cos(theta);
         0 0  0];
    % B = df/du. Angular velocity directly determines heading rate.
    B = [cos(theta) 0;
         sin(theta) 0;
         0          1];
end


%% Differential-drive model
function xDot = robotDynamics(x, u)
    % Project forward velocity onto global x and y axes.
    xDot = [u(1)*cos(x(3));
            u(1)*sin(x(3));
            u(2)];
end


%% Detect new obstacles within range, with noisy position

function [knownObs, isDetected, newDetection] = senseObstacles(x, t, world, knownObs, isDetected, param)
    newDetection = false;
    for i = 1:size(world.newObs, 1)
        % Obstacle data 
        obs = world.newObs(i,:);
        % Sensor range is from robot center to nearest obstacle edge
        inRange = hypot(x(1) - obs(1), x(2) - obs(2)) - obs(3) <= param.sensorRange;

        % Detect each obstacle once after it appears
        if ~isDetected(i) && t >= obs(4) && inRange
            % Add independent Gaussian noise to measured x and y coordinates
            measuredXY = obs(1:2) + param.sensorNoise * randn(1, 2);
            % Update the known map using the measured center and assumed known radius
            knownObs = [knownObs; measuredXY obs(3)];
            isDetected(i) = true;
            % Notify the simulation to check for replanning
            newDetection  = true;
        end
    end
end


%% Replan check
function blocked = isPathBlocked(ref, k, obstacles, param)
    % Obstacle inflation
    inflation = param.robotRadius + param.safetyMargin;
    % Only check the remaining reference, not the part already traveled
    xs = ref.x(k:end);
    ys = ref.y(k:end);

    blocked = false;
    for i = 1:size(obstacles, 1)
        % Distance from each remaining reference point to the obstacle center
        dist = hypot(xs - obstacles(i,1), ys - obstacles(i,2));
        % The path is blocked if any reference point lies inside an inflated obstacle
        if any(dist < obstacles(i,3) + inflation)
            blocked = true;
            return
        end
    end
end


%% Collision check
function clearance = obstacleClearance(x, t, world, param)
    % Include only obstacles that have appeared by the current time.
    present   = world.newObs(:,4) <= t;
    obstacles = [world.staticObs; world.newObs(present, 1:3)];

    % Distance from robot center to obstacle edges
    distObs  = hypot(x(1) - obstacles(:,1), x(2) - obstacles(:,2)) - obstacles(:,3);
    % Distance from robot center to each warehouse wall
    distWall = [x(1), world.width - x(1), x(2), world.height - x(2)];

    % Subtract robot radius from the closest distance to get physical clearance
    clearance = min([distObs; distWall']) - param.robotRadius;
end


%% Performance metrics for one run
function m = computeMetrics(sim)
    % Magnitude of position error
    posErr = hypot(sim.err(:,1), sim.err(:,2));

    m.ReachedGoal    = sim.reachedGoal;
    m.EndTime_s      = sim.t(end);
    % Total distance traveled, sum of distances between consecutive logged positions
    m.Distance_m     = sum(hypot(diff(sim.x(:,1)), diff(sim.x(:,2))));
    % RMS position error
    m.RMSPosError_m  = sqrt(mean(posErr.^2));
    m.MaxPosError_m  = max(posErr);
    m.MinClearance_m = min(sim.clear);
    m.Collision      = any(sim.clear < 0);
    m.NumReplans     = numel(sim.replanTimes);
end


%% empty warehouse map with shelves
function drawMap(world, colShelf)
    % Use equal axis scaling so obstacles remain circular.
    hold on; axis equal; box on;
    axis([0 world.width 0 world.height]);
    drawObstacles(world.staticObs, colShelf);
    xlabel('x [m]'); ylabel('y [m]');
end


%% filled circles for obstacles [x y r]
function h = drawObstacles(obstacles, color)
    % Sample angles to draw circles.
    ang = linspace(0, 2*pi, 30);
    h = [];
    for i = 1:size(obstacles, 1)
        % Draw filled circles using the obstacle center and radius.
        h = patch(obstacles(i,1) + obstacles(i,3)*cos(ang), ...
                  obstacles(i,2) + obstacles(i,3)*sin(ang), color, 'EdgeColor', 'none');
    end
end


%% vertical lines at replanning times
function markTimes(times)
    for t = times
        xline(t, 'k:', 'LineWidth', 1);
    end
end
