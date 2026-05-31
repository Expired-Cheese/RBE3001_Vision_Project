travelTime = 1; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion

model = Model(robot);

%% Live Plotting
% tic
% robot.interpolate_jp([10 10 10 10], 5000);
% 
% 
% 
% while toc < 5
%     model.plot_arm(robot.setpoint_js());
% 
% end

%% Triangle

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

tic
for i = 1:size(jointPositions, 1)
    robot.interpolate_jp(jointPositions(i,:), travelTime);

    while(toc < travelTime*i)
        % Collect data
        % File Format: time j0 j1 j2 j3 j4 EEx EEy EEz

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


    