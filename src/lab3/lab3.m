%% Collecting Triangle Data
robot = Robot();
travelTime = 5000;

pos1 = [243.7001 140.7003 224.3253 0]; % 30 0 0 0
pos2 = [266.9164 -154.1042 120.3613 0]; % -30 20 0 0
pos3 = [217.3740 0 93.7735 0]; % 0 0 60 -50

q1 = robot.ik3001(pos1, [0 0 0 0])
q2 = robot.ik3001(pos2, [0 0 0 0])
q3 = robot.ik3001(pos3, [0 0 0 0])

%           j1 j2 j3 j4
% motion 1:
% motion 2:
% motion 3:
jointValues = []

% [t1] [t2] [t3] [t4]
transforms = []

eeData = []

times = []

robot.interpolate_jp(q1, travelTime)
tic
while toc < travelTime/1000
    jointValues(end + 1, :) = robot.setpoint_js();
    T = robot.setpoint_cp();
    x = T(1,4);
    y = T(2,4);
    z = T(3,4);
    transforms(:, :, end + 1) = T;
    eeData(end + 1, :) = [x y z];
    times(end + 1, :) = toc;
end
robot.interpolate_jp(q2, travelTime)

while toc < (travelTime/1000)*2
    jointValues(end + 1, :) = robot.setpoint_js();
    T = robot.setpoint_cp();
    x = T(1,4);
    y = T(2,4);
    z = T(3,4);
    transforms(:, :, end + 1) = T;
    eeData(end + 1, :) = [x y z];
    times(end + 1, :) = toc;
end
robot.interpolate_jp(q3, travelTime)

while toc < (travelTime/1000)*3
    jointValues(end + 1, :) = robot.setpoint_js();
    T = robot.setpoint_cp();
    x = T(1,4);
    y = T(2,4);
    z = T(3,4);
    transforms(:, :, end + 1) = T;
    eeData(end + 1, :) = [x y z];
    times(end + 1, :) = toc;
end
robot.interpolate_jp(q1, travelTime)

while toc < (travelTime/1000)*4
    jointValues(end + 1, :) = robot.setpoint_js();
    T = robot.setpoint_cp();
    x = T(1,4);
    y = T(2,4);
    z = T(3,4);
    transforms(:, :, end + 1) = T;
    eeData(end + 1, :) = [x y z];
    times(end + 1, :) = toc;

end

writematrix(jointValues, "Lab3JointValues.csv");
writematrix(transforms, "Lab3Transforms.csv");
writematrix(eeData, "Lab3EEData.csv");
writematrix(times, "Lab3Times.csv");

%% Plot Triangle Data

figure;

% Plot each joint vs time

readAngles = readmatrix("Lab3JointValues.csv");
readTransforms = readmatrix("Lab3Transforms.csv");
readTimes = readmatrix("Lab3Times.csv");
readEE = readmatrix("Lab3EEData.csv");

plot(readTimes, readAngles, 'LineWidth', 2)
title("joint vs time")


% Plot three lines representing end-effector positions in x, y, and z (in mm) vs time (in seconds). Be sure to
% have unique lines and legends1.
figure;

plot(readTimes, [readEE(:,1), readEE(:,2) readEE(:, 3)], 'LineWidth', 2)
title("x, y, and z vs time")

% Plot a 3D path representing the trajectory followed by the arm as it traversed all 3
% setpoints
figure;

plot3(readEE(:, 1), readEE(:, 2), readEE(:, 3), 'LineWidth', 2)
title("3D path")

model = Model(robot);
figure
model.plot_arm(q1)
figure
model.plot_arm(q2)
figure
model.plot_arm(q3)

