%% Setup robot and positions
travelTime = 2; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion

pos1 = [243.7001 140.7003 224.3253 0]; % 30 0 0 0
pos2 = [266.9164 -154.1042 120.3613 0]; % -30 20 0 0
pos3 = [217.3740 0 93.7735 0]; % 0 0 60 -50

positions = [pos1; pos2; pos3];


% Compute joint values for each task space position
qVals = zeros(4, 4); % Joint positions for each of three task positions
for i = 1:3
    qVals(i,:) = robot.ik3001(positions(i, :), [0 0 0 0]); % Get joint vals for position
end
qVals(4,:) = qVals(1, :); % Make first and last position the same

%% Run fastest speed (servo_js)
% Used to get a minimum time for the motion to use later

fastqs = []
fasttimes = []


robot.interpolate_jp(qVals(1,:), travelTime*1000); % Move to start position
pause(travelTime);

shortTimes = ones(1,3);
for i = 2:4
    tic;
    robot.servo_js(qVals(i, :));
    while abs(robot.setpoint_js() - robot.goal_js) > 0.1
        fastqs(end + 1, :) = robot.setpoint_js();
        fasttimes(end + 1) = toc;
    end
    shortTimes(1, i-1) = toc;
end
       
%% Compute coefficients

longTimes = shortTimes * 3; % Times for trajectory motions
cofs = zeros(4, 4, 3); % Joint positions for each of three task positions
for mot = 1:3 % For each of three motions (1-2, 2-3, 3-4)
    for jnt = 1:4 % For each of four joints
        cofs(:,jnt, mot) = Traj_Planner.cubic_traj(0,longTimes(mot), 0,0, qVals(mot,jnt),qVals(mot+1,jnt)); % Save cofs for joint
    end
end

%% Compute x, y, and z coefficients

longTimes = shortTimes * 3;
cofs = zeros(6,3,3); % 4 for cubic, 6 for quintic
for mot = 1:3
    for coord = 1:3
        cofs(:, coord, mot) = Traj_Planner.quintic_traj(0, longTimes(mot), 0, 0, positions(mot, coord), positions(1+mod(mot, 3), coord), 0, 0); % Save cofs for coord (x y or z)
    end
end

%% Move along trajectories

% Set up multidimensional arrays to save values for each motion
% qs = zeros(1,4,3);
% times = zeros(1,1,3);
qs = [];
times = [];
positions = zeros(1, 3);
endTimes = [0 0 0]
for mot = 1:3 % For each of the three motions
    % Run the motion and save the data
    [qsReturn, timesReturn] = robot.run_trajectory(cofs(:,:,mot), longTimes(mot), false);
    endTimes(mot + 1) = endTimes(mot) + timesReturn(end);
    qs(end+1:end+size(qsReturn, 1),:) = qsReturn;
    times(1,end+1:end+size(timesReturn,2)) = timesReturn + endTimes(mot);

end

writematrix(qs, "Lab3qs.csv")
writematrix(positions, "Lab3positions.csv")
writematrix(times, "Lab3times.csv")


%% Plot
positions = zeros(1, 3);
newTimes = []
% newFastTimes = fasttimes
% fastPositions = zeros(1,3);
% Get rid of mysterious 0s
for i = 1:size(times, 2)
    if times(i) ~= 0 || i == 1
        newTimes(end + 1) = times(i);
    end
end

% for i = 1:size(newFastTimes, 2)
%         newFastTimes(end + 1) = fasttimes(i);
% end

for i = 1:size(qs, 1)
    T = robot.fk3001(qs(i, :));
    positions(i, :) = [T(1, 4), T(2, 4), T(3, 4)];
end

% for i = 1:size(fastqs, 1)
%     T = robot.fk3001(fastqs(i, :));
%     fastPositions(i, :) = [T(1, 4), T(2, 4), T(3, 4)];
% end

%% Plot Fast 
figure

size(newFastTimes, 2)
size(fastPositions)
plot3(fastPositions(:, 1), fastPositions(:, 2), fastPositions(:, 3))

%%
figure;

% Plot each joint vs time
size(newTimes, 2)
size(qs, 1)
plot(transpose(newTimes), qs(:, :, 1), 'LineWidth', 2)


title("joint vs time")

%%
% Plot three lines representing end-effector positions in x, y, and z (in mm) vs time (in seconds). Be sure to
% have unique lines and legends1.
figure;

posPlot = plot(newTimes, [positions(:,1), positions(:,2) positions(:, 3)], 'LineWidth', 2)
title("x, y, and z vs time")
legend()

%%
% Plot a 3D path representing the trajectory followed by the arm as it traversed all 3
% setpoints
figure;

plot3(positions(:, 1), positions(:, 2), positions(:, 3), 'LineWidth', 2)
title("3D path")

%%
figure
subplot(3, 1, 1) 

posPlot = plot(newTimes, [positions(:,1), positions(:,2) positions(:, 3)], 'LineWidth', 2)
title("x, y, and z vs time")
legend()

subplot(3, 1, 2) 
xVel = diff(positions(:, 1))./diff(transpose(newTimes));
yVel = diff(positions(:, 2))./diff(transpose(newTimes));
zVel = diff(positions(:, 3))./diff(transpose(newTimes));

plot(newTimes(2:end), xVel, 'LineWidth', 2)
hold on
plot(newTimes(2:end), yVel, 'LineWidth', 2)
plot(newTimes(2:end), zVel, 'LineWidth', 2)
hold off

subplot(3, 1, 3) 
xAccel = diff(xVel);
yAccel = diff(yVel);
zAccel = diff(zVel);
plot(newTimes(3:end), xAccel, 'LineWidth', 2)
hold on
plot(newTimes(3:end), yAccel, 'LineWidth', 2)
plot(newTimes(3:end), zAccel, 'LineWidth', 2)
hold off



