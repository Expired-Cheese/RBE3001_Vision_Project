%% Setup robot
travelTime = 2; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode
%% Program 

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion
timeTable = [];
robotPos = [];
%% Lab 1 Sign offs 
lineColors = ['rgbm']; % Create variable to control line colors for each subplot

f1 = figure('Name','Joint Movement','NumberTitle','off');
data = csvread('M.csv');

% Loop through data to create figure with four subplots
for i = 0:3
    % Add plot to the figure
    subplot(2,2,i+1); % Change subplot location
    plot(data(:,1), data(:,i+2), lineColors(i+1), 'LineWidth', 2);

    % Change the x and y axes limits to consistently scale all plots.
    xlim([0 travelTime]);
    ylim([-5 50]);
    title('Line Plot of Joint Angle vs Time');
    xlabel('Time in Seconds');
    ylabel('Joint Angle in Degrees');
    legendVal = ['Joint ' num2str(i+1)];
    legend(legendVal);
    legend('Location', 'northwest');
end

% Read data from the csv file
f2 = figure('Name','Histogram','NumberTitle','off');
data = csvread('M.csv');

% Take the time data only (the first column)
data = data(:,1);

% Subtract the value ahead from the value before to get the 
% time between each consecutive pair of readings
timesteps = data(2:end) - data(1:(end-1));
timesteps = timesteps*1000;
histogram(timesteps)
title('Histogram of the Time Between Readings');
xlabel('Time Between Readings in Milliseconds') 
ylabel('Frequency')

   %% Lab Report Data

   % sets up robot to "origin" position
   robot.servo_js([0,0,0,0]);
   pause(travelTime); % Wait for trajectory completion

   timeTable = []; % creates matrices for csv file and plots
   robotPos = [];

   tic; % Start timer
   robot.interpolate_jp([45, 0, 0, 0], travelTime*1000); % Write joint values

    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end

f3 = figure('Name','Joint Movement','NumberTitle','off');

% Add plot to the top left position in a 2x2 grid of subplots
plot(timeTable(:,1), robotPos(:,1), 'red', 'LineWidth', 2);

% Change the x and y axes limits to consistently scale all plots.
xlim([0 travelTime])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees') 
% legend('Movement 1','Movement 2','Movement 3')
legend('Location', 'northwest')

robot.servo_js([0,0,0,0]);
pause(travelTime);

timeTable = [];
robotPos = [];

tic; % Start timer
   robot.interpolate_jp([45, 0, 0, 0], travelTime*1000); % Write joint values

    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end

hold on
plot(timeTable(:,1), robotPos(:,1), 'blue', 'LineWidth', 2);


 
robot.servo_js([0,0,0,0]);
pause(travelTime);

timeTable = [];
robotPos = [];

tic; % Start timer
   robot.interpolate_jp([45, 0, 0, 0], travelTime*1000); % Write joint values

    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end
    
plot(timeTable(:,1), robotPos(:,1), 'magenta', 'LineWidth', 2);

legend('Movement 1','Movement 2','Movement 3')
%% question 2

   % sets up robot to "origin" position
   robot.servo_js([0,0,0,0]);
   pause(travelTime); % Wait for trajectory completion

   timeTable = []; % creates matrices for csv file and plots
   robotPos = [];

   tic; % Start tim  
   robot.servo_js([45, 0, 0, 0]); % Write joint valueser
  
    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end

f3 = figure('Name','Joint Movement','NumberTitle','off');

% Add plot to the top left position in a 2x2 grid of subplots
plot(timeTable(:,1), robotPos(:,1), 'red', 'LineWidth', 2);

% Change the x and y axes limits to consistently scale all plots.
xlim([0 0.6])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees') 
% legend('Movement 1','Movement 2','Movement 3')
legend('Location', 'northwest')

robot.servo_js([0,0,0,0]);
pause(travelTime);

timeTable = [];
robotPos = [];

tic; % Start timer
    robot.servo_js([45, 0, 0, 0]); % Write joint values
    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end

hold on
plot(timeTable(:,1), robotPos(:,1), 'blue', 'LineWidth', 2);


 
robot.servo_js([0,0,0,0]);
pause(travelTime);

timeTable = [];
robotPos = [];

tic; % Start timer
   robot.servo_js([45, 0, 0, 0]); % Write joint values

    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end
    
plot(timeTable(:,1), robotPos(:,1), 'magenta', 'LineWidth', 2);

legend('Movement 1','Movement 2','Movement 3')

%% Question 3

robot.writeJoints(0); % Write joints to zero position
pause(travelTime); % Wait for trajectory completion
timeTable = [];
robotPos = [];


    robot.interpolate_jp([45, 0, 0, 0], travelTime*1000); % Write joint values

    tic; % Start timer

    while toc < travelTime
        robotPos(end+1,:) = robot.setpoint_js();
        timeTable(end+1,1) = toc; 
    end

    csvPrepper = [timeTable robotPos]; % Concatenate two matrices to prep for csv
    writematrix(csvPrepper,'M.csv')
   % type 'M.csv'

% Read data from the csv file
f4 = figure('Name','Histogram','NumberTitle','off');
data = csvread('M.csv');

% Take the time data only (the first column)
data = data(:,1);

% Subtract the value ahead from the value before to get the 
% time between each consecutive pair of readings
timesteps = data(2:end) - data(1:(end-1));
timesteps = timesteps*1000;
histogram(timesteps)
xlim([15.6,16.4])
title('Histogram of the Time Between Readings');
xlabel('Time Between Readings in Milliseconds') 
ylabel('Frequency')

%% Question 4

pos = [10, 10, 10, 10 ; 
       30, -30, 15, 15; 
      -50, 20, -45, -5;
       90, -20, -90, -15];
counter = [1,2,3,4];
number = 4;

graphTitle = ["Base Joint Movement", "Joint 1 Movement", "Joint 2 Movement", "Joint 3 Movement"];
lineColor = ["blue", "green", "magenta", "black"];

for i = 1:number
 robot.writeJoints(0); % Write joints to zero position
 pause(travelTime); % Wait for trajectory completion
 timeTable = [];
 robotPos = [];

  robot.interpolate_jp([pos(i,1),pos(i,2),pos(i,3),pos(i,4)], travelTime*1000);

  tic;

    while toc < travelTime
            robotPos(end+1,:) = robot.setpoint_js();
            timeTable(end+1,1) = toc; 
    end

figure('Name',graphTitle(i),'NumberTitle','off');

    for j = 1:number
    % Add plot to the top left position in a 2x2 grid of subplots
        subplot(2,2,counter(:,j));
        plot(timeTable(:,1), robotPos(:,j), lineColor(j), 'LineWidth', 2);
    % Change the x and y axes limits to consistently scale all plots.
        xlim([0 travelTime])
        ylim([-90 90])
        title('Line Plot of Joint Angle vs Time');
        xlabel('Time in Seconds') 
        ylabel('Joint Angle in Degrees') 
        legend('Location', 'northwest')
    end
end

%% Question 5

pos = [10, 10, 10, 10 ; 
       30, -30, 15, 15; 
      -50, 20, -45, -5;
       90, -20, -90, -15];
counter = [1,2,3,4];
number = 4;

graphTitle = ["Movement 1", "Movement 2", "Movement 3", "Movement 4"];
lineColor = ["blue", "green", "magenta", "black"];



for i = 1:number
 robot.writeJoints(0); % Write joints to zero position
 pause(travelTime); % Wait for trajectory completion
 timeTable = [];
 robotPos = [];
 timeTableS = [];
 robotPosS = [];

 robot.interpolate_jp([pos(i,1),pos(i,2),pos(i,3),pos(i,4)], travelTime*1000);

  tic;

    while toc < travelTime
           robotPos(end+1,:) = robot.setpoint_js();
           timeTable(end+1,1) = toc; 
    end

    robot.writeJoints(0); % Write joints to zero position
    pause(travelTime); % Wait for trajectory completion
    robot.servo_js([pos(i,1),pos(i,2),pos(i,3),pos(i,4)]); % Write joint values

  tic; % Start timer

        while toc < travelTime
            robotPosS(end+1,:) = robot.setpoint_js();
            timeTableS(end+1,1) = toc; 
        end

   figure('Name',graphTitle(i),'NumberTitle','off');

    for j = 1:number
    % Add plot to the top left position in a 2x2 grid of subplots
        subplot(2,2,counter(:,j));
        plot(timeTable(:,1), robotPos(:,j), lineColor(j), 'LineWidth', 2);
        hold on
        plot(timeTableS(:,1), robotPosS(:,j), "cyan", 'LineWidth', 2);
        hold off
    % Change the x and y axes limits to consistently scale all plots.
        xlim([0 travelTime])
        ylim([-90 90])
        title('Line Plot of Joint Angle vs Time');
        xlabel('Time in Seconds') 
        ylabel('Joint Angle in Degrees') 
        legend('Interpolation', 'Immediate')
        legend('Location', 'northwest')
    end
end
