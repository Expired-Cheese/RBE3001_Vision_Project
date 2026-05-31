%% Setup robot
travelTime = 1; % Defines the travel time
robot = Robot(); % Creates robot object
robot.writeTime(travelTime); % Write travel time
robot.writeMotorState(true); % Write position mode
%% Lab #3 - inverse kinematics
% % Define symbolic variables
% syms t1 t2 t3 x y z
% 
% % Define the equations
% eq1 = x == 130.2300*cos(t2 - 1.3854)*cos(t1) + ...
%             257.4000*cos(t2 - 1.3854)*cos(t3 + 1.3854)*cos(t1) - ...
%             257.4000*sin(t2 - 1.3854)*sin(t3 + 1.3854)*cos(t1);
% 
% eq2 = y == 130.2300*cos(t2 - 1.3854)*sin(t1) + ...
%             257.4000*cos(t2 - 1.3854)*cos(t3 + 1.3854)*sin(t1) - ...
%             257.4000*sin(t2 - 1.3854)*sin(t3 + 1.3854)*sin(t1);
% 
% eq3 = z == 96.3260 - 257.4000*cos(t2 - 1.3854)*sin(t3 + 1.3854) - ...
%             257.4000*cos(t3 + 1.3854)*sin(t2 - 1.3854) - ...
%             130.2300*sin(t2 - 1.3854);
% 
% simplify(eq1);
% simplify(eq3);
% simplify(eq2);
% 
% % Solve the system of equations for t1, t2, and t3
% solutions = solve([eq1, eq2, eq3], [t1, t2, t3]);
% atan2
% % Display the solutions
% t1_sol = solutions.t1
% t2_sol = solutions.t2
% t3_sol = solutions.t3

syms x_4 y_4 z_4 x_c y_c z_c;

% wLen = sqrt(x_4^2 + y_4^2 + (z_4-L0)^2)

a = deg2rad(10.619);

B = x_c/sqrt(x_c^2 + y_c^2);
A = sqrt(1 - B^2);


t1 = [atan2(A, B), atan2(-A, B)];

D = -(130.23^2 + 124^2 - (x_4^2 + y_4^2 + z_4^2))/(2*130.23*124);
C = sqrt(1 - D^2);

t2 = [atan2(C, D)-a, atan2(-C, D)-a];

alpha = atan2( sqrt(x_4^2 + y_4^2), (z_4 - 96.326)^2 );
beta = [atan2(sqrt(1 - ( (130.23^2 + x_4^2 + y_4^2 + (z_4 - 96.326)^2 - 124^2)/(2 * 130.23 * sqrt(x_4^2 + y_4^2 + (z_4 - 96.326)^2)))^2), (130.23^2 + x_4^2 + y_4^2 + (z_4 - 96.326)^2 - 124^2)/(2 * 130.23 * sqrt(x_4^2 + y_4^2 + (z_4 - 96.326)^2))) ...
    atan2(-sqrt(1 - ( (130.23^2 + x_4^2 + y_4^2 + (z_4 - 96.326)^2 - 124^2)/(2 * 130.23 * sqrt(x_4^2 + y_4^2 + (z_4 - 96.326)^2)))^2), (130.23^2 + x_4^2 + y_4^2 + (z_4 - 96.326)^2 - 124^2)/(2 * 130.23 * sqrt(x_4^2 + y_4^2 + (z_4 - 96.326)^2))) ...
    ];

t3 = alpha - beta;