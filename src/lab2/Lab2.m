%% Setup
travelTime = 1; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion

model = Model(robot); % Model object used for plotting operations

%% Live Plotting
robot.interpolate_jp([10 10 10 10], 5000);


% Plot the arm position while in motion
while toc < 5
    model.plot_arm(robot.setpoint_js());

end

%% Triangle Data Collection

% Move to the three different joint positions
% Assume that the robot is starting in the home position (the first vertex)
jointPositions = [0  30 0  0;
                  0  0  30 0;
                  0  0  0  0; ];

% Set the travel time so that each motion takes 5 seconds
travelTime = 5;
robot.writeTime(travelTime);

times = [];
jointAngleData = [];
EEData = [];

% Loop through positions to move to while collecting motion data
for i = 1:size(jointPositions, 1)
    robot.interpolate_jp(jointPositions(i,:), travelTime);

    while(toc < travelTime*i)
        % Collect data
        % File Format: time j0 j1 j2 j3 EEx EEy EEz

        times(end + 1, 1) = toc;
    
        % Get current joint angles
        
        jointAngleData(end + 1, :) = robot.setpoint_js();

        % Get xyz of EE
        T = robot.setpoint_cp();
        x = T(1,4);
        y = T(2,4);
        z = T(3,4);

        EEData(end + 1, :) = [x y z];

    end

end

%% Triangle Plotting From Matrix.CSV

% Use the logged data to create a plot with three lines representing the joint angles (in degrees) vs
% time (in seconds), using unique lines and legends. Be sure all plots have well-labeled axes with units.

figure;

% Plot each joint vs time
data = readmatrix("Matrix.csv");
readTimes = data(:, 1);
readAngles = data(:, 2:5);
readEE = data(:, 6:8);

plot(readTimes, readAngles, 'LineWidth', 2)


% Plot two lines representing end-effector positions in x and z (in mm) vs time (in seconds). Be sure to
% have unique lines and legends1.
figure;

plot(readTimes, [readEE(:,1) readEE(:, 3)], 'LineWidth', 2)

% Plot a 2D path representing the trajectory in the x−z plane followed by the arm as it traversed all 3
% setpoints, and overlay the triangle vertices with points of a different color or style.
figure;

plot(readEE(:, 1), readEE(:, 3), 'LineWidth', 2)
hold on
pos0 = robot.fk3001([0 0 0 0]);
plot(pos0(1, 4), pos0(3, 4), 'ro', 'LineWidth',7)
for i = 1:3
    pos = robot.fk3001(jointPositions(i, :));
    plot(pos(1, 4), pos(3, 4), 'ro', 'LineWidth', 7)
end
hold off

% Repeat part c) this time in the x − y plane. Plot this for the same trajectory in the x-z plane in order
% to see if the arm drifts in the y direction at all during the motion in the x-z plane
figure;

plot(readEE(:, 1), readEE(:, 2), 'LineWidth', 2)
