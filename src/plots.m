data = csvread('M.csv');

% Add plot to the top left position in a 2x2 grid of subplots
subplot(2,2,1);
plot(data(:,1), data(:,2), 'red', 'LineWidth', 2);
% Change the x and y axes limits to consistently scale all plots.
xlim([0 6])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees') 
legend('Joint 0')
legend('Location', 'northwest')

% Add plot to the top right position in a 2x2 grid of subplots
subplot(2,2,2);
plot(data(:,1), data(:,3), 'green', 'LineWidth', 2);
% Change the x and y axes limits to consistently scale all plots.
xlim([0 6])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees') 
legend('Joint 1')
legend('Location', 'northwest') 

% Add plot to the bottom left position in a 2x2 grid of subplots
subplot(2,2,3);
plot(data(:,1), data(:,4), 'blue', 'LineWidth', 2);
% Change the x and y axes limits to consistently scale all plots.
xlim([0 6])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees') 
legend('Joint 2')
legend('Location', 'northwest')

% Add plot to the bottom right position in a 2x2 grid of subplots
subplot(2,2,4);
plot(data(:,1), data(:,5), 'magenta', 'LineWidth', 2);
% Change the x and y axes limits to consistently scale all plots.
xlim([0 6])
ylim([0 50])
title('Line Plot of Joint Angle vs Time');
xlabel('Time in Seconds') 
ylabel('Joint Angle in Degrees')
legend('Joint 3')
legend('Location', 'northwest')