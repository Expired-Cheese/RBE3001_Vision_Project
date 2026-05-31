function T = lab_2_live_plot(joint_goals)

travelTime = 1; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion

model = Model(robot);


% jointPositions = [0  30 0  0;
%                   0  0  30 0;
%                   0  0  0  0; 
%                   0 0 0 0
%                   0 0 0 0];

% Set the travel time so that each motion takes 5 seconds
travelTime = 10;
robot.writeTime(travelTime);

tic
robot.interpolate_jp(joint_goals, travelTime * 1000);
while toc < travelTime
    setpoints = robot.setpoint_js();
    model.plot_arm(setpoints);
end

T = robot.setpoint_cp();
robot.setpoint_js()
