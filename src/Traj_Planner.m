classdef Traj_Planner
    %TRAJ_PLANNER Calculate various trajectories
    %   A collection of operations necessary for calculating trajectories 
    %   for joint and task spaces
    
    properties
        Property1
    end
    
    methods
%         function self = Traj_Planner()
%             %TRAJ_PLANNER Construct an instance of the trajectory planner class
%             %   Detailed explanation goes here
%             self.Property1 = inputArg1 + inputArg2;
%         end
    end

    methods (Static)
        function cofs = cubic_traj(t0, tf, v0, vf, p0, pf)
            %CUBIC_TRAJ Calculate cubic trajectory coefficients
            %   Use input arguments to calculate the coefficients needed
            %   for trajectory planning polynomial functions
            %   t0 - Initial time for motion start
            %   tf - Final time for motion end
            %   v0 - Initial velocity at motion start
            %   vf - Final velocity at motion end
            %   p0 - Initial position (mm or deg)
            %   pf - Final position (mm or deg)
            timeMat = [1 t0 t0^2 t0^3;
                        0 1 2*t0 3*t0^2;
                        1 tf tf^2 tf^3;
                        0 1 2*tf 3*tf^2]; % Matrix of times used to calculate a's
            posVelMat = [p0; v0; pf; vf]; % Matrix of position and velocities
            cofs = timeMat^-1 * posVelMat;
        end

        function cofs = quintic_traj(t0, tf, v0, vf, p0, pf, a0, af)
            %QUINTIC_TRAJ Calculate quintic trajectory coefficients
            %   Use input arguments to calculate the coefficients needed
            %   for trajectory planning polynomial functions
            %   t0 - Initial time for motion start
            %   tf - Final time for motion end
            %   v0 - Initial velocity at motion start
            %   vf - Final velocity at motion end
            %   p0 - Initial position (mm or deg)
            %   pf - Final position (mm or deg)
            %   a0 - Initial acceleration for motion start
            %   af - Final acceleration at motion end
            timeMat =  [1 t0 t0^2 t0^3 t0^4 t0^5;
                        0 1 2*t0 3*t0^2 4*t0^3 5*t0^4;
                        0 0 2    6*t0   12*t0^2 20*t0^3;
                        1 tf tf^2 tf^3 tf^4 tf^5;
                        0 1 2*tf 3*tf^2 4*tf^3 5*tf^4;
                        0 0 2    6*tf   12*tf^2 20*tf^3]; % Matrix of times used to calculate a's
            posVelMat = [p0; v0; a0; pf; vf; af]; % Matrix of position and velocities
            cofs = timeMat^-1 * posVelMat;

        end
    end
end

