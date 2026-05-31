% Read data from the csv file
data = csvread('M.csv');

% Take the time data only (the first column)
data = data(:,1);


% Subtract the value ahead from the value before to get the 
% time between each consecutive pair of readings
timesteps = data(2:end) - data(1:(end-1));
timesteps = rmoutliers(timesteps)
timesteps = timesteps*1000;
histogram(timesteps)
title('Histogram of the Time Between Readings');
xlabel('Time Between Readings in Milliseconds') 
ylabel('Frequency')



% Also report the mean, median, maximum, and minimum time step for that motion.
timestepMean = mean(timesteps)
timestepMedian = median(timesteps)
timestepMax = max(timesteps)
timestepMin = min(timesteps)