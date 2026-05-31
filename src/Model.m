classdef Model
    %MODEL Class for modeling the robot arm as a series of sticks in a 3D environment
    %   Can be used for single or live plotting operations
    
    properties
        robot; % Robot class object for which to plot the link configurations
        plotStyleStr = "o-k"; % Line styling for robot links/joints
        axesColors = 'rgb'; % Colors for coordinate axes (XYZ)
        maximumReachH = 400; % Maximum reach of the robot horizontally (mm)
        maximumReachV = 500; % Maximum reach of the robot vertically (mm)
    end
    
    methods
        function self = Model(robotObj)
            %MODEL Create object of Model class
            %robotObj Object from the Robot class
            self.robot = robotObj;
        end

        % Creates a 3D plot of the robot arm with lines representing links
        % also adds intermediate frame axes to each joint
        % q - 1x4 matrix of joint angles (in degrees)
        function plot_arm(self, q)
            self.robot.oldfk3001(q); % Update intermediate transformations
            [~, ~, zDim] = size(self.robot.interT.tMatrices);
            q = deg2rad(q); % Convert joint angles to radians

            % Get updated intermediate transformation matrices
            self.robot.updateT(q);
            
            % Create 3D plot by plotting a line between each joint
            for i = 1:zDim
                [r1Val, r2Val, r3Val] = self.robot.getInterTPoint(i);
                self.plotAxes(r1Val, r2Val, r3Val, i); % Add frame axes
                if i==1
                    zeroer = {0,0,0};
                    [prevR1, prevR2, prevR3] = zeroer{:};
                else
                    [prevR1, prevR2, prevR3] = self.robot.getInterTPoint(i-1);
                end
                % Create line
                plot3([prevR1 r1Val], [prevR2 r2Val], [prevR3 r3Val], self.plotStyleStr, 'LineWidth', 3);
            end

            % Set limits of plot to ensure consistent scaling, critical for quivers
            xlim([-self.maximumReachH self.maximumReachH]);
            ylim([-self.maximumReachH self.maximumReachH]);
            zlim([0 self.maximumReachV]); % Limit -Z to zero since we can't go below Z0
            hold off
            drawnow
        end

        % Plot 3 quivers at a specified point in directions of frame axes
        % r1Val - X location of the frame
        % r2Val - Y location of the frame
        % r3Val - Z location of the frame
        % matLocD - The layer value of the desired matrix from the 3D
        % intermediate matrix
        function plotAxes(self, r1Val, r2Val, r3Val, matLocD)
            for i = 1:3
                quiver3(r1Val, r2Val, r3Val, self.robot.interT.get(1,i,matLocD), ...
                    self.robot.interT.get(2,i,matLocD), self.robot.interT.get(3,i,matLocD), ...
                    50, self.axesColors(i), 'LineWidth', 2)
                hold on
            end
        end
        
    end
end

