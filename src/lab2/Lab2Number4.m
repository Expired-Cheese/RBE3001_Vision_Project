%% Setup robot
travelTime = 1; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode
%% Program 

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion


% Set the travel time so that each motion takes 5 seconds
travelTime = 5;
robot.writeTime(travelTime);
results = [];

for i = 1:5
    robot.interpolate_jp([20 -20 -20 20], travelTime*1000);
    pause(travelTime);
    robot.interpolate_jp([0 0 0 0], travelTime*1000);
    pause(travelTime);
    results(:, :, i) = robot.setpoint_cp();
end

%% Collect relevant data from results

positions = [];

for i = 1:5
    pos = results(:,:,i);
    pos = pos(1:3, 4);
    positions(:, i) = pos;
end

%% Plot results
positions = readmatrix("Number4Positions.csv");
hold on
plot3([0 positions(1, 1)], [0 positions(2, 1)], [0 positions(3, 1)], "->red", 'LineWidth', 2);
plot3([0 positions(1, 2)], [0 positions(2, 2)], [0 positions(3, 2)], "->g", 'LineWidth', 2);
plot3([0 positions(1, 3)], [0 positions(2, 3)], [0 positions(3, 3)], "->b", 'LineWidth', 2);
plot3([0 positions(1, 4)], [0 positions(2, 4)], [0 positions(3, 4)], "->m", 'LineWidth', 2);
plot3([0 positions(1, 5)], [0 positions(2, 5)], [0 positions(3, 5)], "->k", 'LineWidth', 2);

legend('movement 1', 'movement 2', 'movement 3', 'movement 4', 'movement 5')

d = 0.01 % Offset to show more of the arrow and not just the tip
xlim([min(positions(1, :)) - d, max(positions(1, :))])
ylim([min(positions(2, :)) - d, max(positions(2, :))])
zlim([min(positions(3, :)) - d, max(positions(3, :))])

averagePos = mean(positions, 2)
% theoreticalHome = robot.fk3001([0 0 0 0])
theoreticalHome = readmatrix("theoreticalHome.csv");
errors = positions - theoreticalHome(1:3, 4)
rowRmses = rms(errors, 2)
colRmses = rms(errors, 1)


function result = rms(x, dim)
    % Compute RMS for each row
    % Square each element, take the mean along the columns, and then square root
    result = sqrt(mean(x.^2, dim));
end

