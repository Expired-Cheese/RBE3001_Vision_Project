fastPositions = readmatrix("fastPositionsNumber6.csv")
cubicJointSpace = readmatrix("PositionsCubicJointSpaceNumber6.csv")
cubicTaskSpace = readmatrix("PositionsCubicTaskSpaceNumber6.csv")

plot3(fastPositions(:, 1), fastPositions(:, 2), fastPositions(:, 3), 'LineWidth', 2)
hold on
plot3(cubicJointSpace(:, 1), cubicJointSpace(:, 2), cubicJointSpace(:, 3), 'LineWidth', 2)
hold on
plot3(cubicTaskSpace(:, 1), cubicTaskSpace(:, 2), cubicTaskSpace(:, 3), 'LineWidth', 2)