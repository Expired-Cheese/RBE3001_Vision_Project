% (c) 2023 Robotics Engineering Department, WPI
% Skeleton Robot class for OpenManipulator-X Robot for RBE 3001

classdef Robot < OM_X_arm
    % Many properties are abstracted into OM_X_arm and DX_XM430_W350. classes
    % Hopefully, you should only need what's in this class to accomplish everything.
    % But feel free to poke around!
    properties
        mDim; % Stores the robot link dimentions (mm)
        mOtherDim; % Stores extraneous second link dimensions (mm)
        finalGoals = zeros(1,4) % Stores the goals returned by goal_js
        interT = IntermediateT(zeros(4,4,5)); % Intermediate Transformation matrices
        % finalGoals is updated whenever writeJoints, servo_js, or
        % interpolate_jp are called.
    end

    methods
        % Creates constants and connects via serial
        % Super class constructor called implicitly
        % Add startup functionality here
        function self = Robot()
            % Change robot to position mode with torque enabled by default
            % Feel free to change this as desired
            self.writeMode('p');
            self.writeMotorState(true);

            % Set the robot to move between positions with a 5 second profile
            % change here or call writeTime in scripts to change
            self.writeTime(2);
        end

        % Sends the joints to the desired angles
        % goals [1x4 double] - angles (degrees) for each of the joints to go to
        function writeJoints(self, goals)
            % Set the finalGoals for if/when goal_js is called
            self.finalGoals = goals;
            goals = mod(round(goals .* DX_XM430_W350.TICKS_PER_DEG + DX_XM430_W350.TICK_POS_OFFSET), DX_XM430_W350.TICKS_PER_ROT);
            self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.GOAL_POSITION, goals);
        end

        % Creates a time based profile (trapezoidal) based on the desired times
        % This will cause writePosition to take the desired number of
        % seconds to reach the setpoint. Set time to 0 to disable this profile (be careful).
        % time [double] - total profile time in s. If 0, the profile will be disabled (be extra careful).
        % acc_time [double] - the total acceleration time (for ramp up and ramp down individually, not combined)
        % acc_time is an optional parameter. It defaults to time/3.
      
        function writeTime(self, time, acc_time)
            if (~exist("acc_time", "var"))
                acc_time = time / 3;
            end

            time_ms = time * DX_XM430_W350.MS_PER_S;
            acc_time_ms = acc_time * DX_XM430_W350.MS_PER_S;

            disp("time")
            disp(time_ms)
            disp("acc time")
            disp(acc_time_ms)

            self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC, acc_time_ms);
            self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL, time_ms);
        end
        
        % Sets the gripper to be open or closed
        % Feel free to change values for open and closed positions as desired (they are in degrees)
        % open [boolean] - true to set the gripper to open, false to close
        function writeGripper(self, open)
            if open
                self.gripper.writePosition(-35);
            else
                self.gripper.writePosition(55);
            end
        end

        % Sets position holding for the joints on or off
        % enable [boolean] - true to enable torque to hold last set position for all joints, false to disable
        function writeMotorState(self, enable)
            self.bulkReadWrite(DX_XM430_W350.TORQUE_ENABLE_LEN, DX_XM430_W350.TORQUE_ENABLE, enable);
        end

        % Supplies the joints with the desired currents
        % currents [1x4 double] - currents (mA) for each of the joints to be supplied
        function writeCurrents(self, currents)
            currentInTicks = round(currents .* DX_XM430_W350.TICKS_PER_mA);
            self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.GOAL_CURRENT, currentInTicks);
        end

        % Change the operating mode for all joints:
        % https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#operating-mode11
        % mode [string] - new operating mode for all joints
        % "current": Current Control Mode (writeCurrent)
        % "velocity": Velocity Control Mode (writeVelocity)
        % "position": Position Control Mode (writePosition)
        % Other provided but not relevant/useful modes:
        % "ext position": Extended Position Control Mode
        % "curr position": Current-based Position Control Mode
        % "pwm voltage": PWM Control Mode
        function writeMode(self, mode)
            switch mode
                case {'current', 'c'} 
                    writeMode = DX_XM430_W350.CURR_CNTR_MD;
                case {'velocity', 'v'}
                    writeMode = DX_XM430_W350.VEL_CNTR_MD;
                case {'position', 'p'}
                    writeMode = DX_XM430_W350.POS_CNTR_MD;
                case {'ext position', 'ep'} % Not useful normally
                    writeMode = DX_XM430_W350.EXT_POS_CNTR_MD;
                case {'curr position', 'cp'} % Not useful normally
                    writeMode = DX_XM430_W350.CURR_POS_CNTR_MD;
                case {'pwm voltage', 'pwm'} % Not useful normally
                    writeMode = DX_XM430_W350.PWM_CNTR_MD;
                otherwise
                    error("setOperatingMode input cannot be '%s'. See implementation in DX_XM430_W350. class.", mode)
            end
       

            lastVelTimes = self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL);
            lastAccTimes = self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC);

            self.writeMotorState(false);
            self.bulkReadWrite(DX_XM430_W350.OPR_MODE_LEN, DX_XM430_W350.OPR_MODE, writeMode);
            self.writeTime(lastVelTimes(1) / 1000, lastAccTimes(1) / 1000);
            self.writeMotorState(true);
        end

        % Gets the current joint positions, velocities, and currents
        % readings [3x4 double] - The joints' positions, velocities,
        % and efforts (deg, deg/s, mA)
        function readings = getJointsReadings(self)
            readings = zeros(3,4);
            
            readings(1, :) = (self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION) - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            readings(2, :) = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL;
            readings(3, :) = self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.CURR_CURRENT) ./ DX_XM430_W350.TICKS_PER_mA;
        end

        % Sends the joints at the desired velocites
        % vels [1x4 double] - angular velocites (deg/s) for each of the joints to go at
        function writeVelocities(self, vels)
            vels = round(vels .* DX_XM430_W350.TICKS_PER_ANGVEL);
            self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.GOAL_VELOCITY, vels);
        end


        % Returns joint position and/or velocity
        % GETPOS [boolean] - Flag to indicate position return is desired
        % GETVEL [boolean] - Flag to indicate velocity return is desired
        function posVelReadings = measured_js(self, GETPOS, GETVEL)
            posVelReadings = zeros(2,4);

            if GETPOS % If position desired
            
                posVelReadings(1, :) = (self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION) - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
                if GETVEL % If velocity and position desired
                    posVelReadings(2, :) = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL;
                end
            elseif GETVEL
                posVelReadings(2, :) = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL;
            end
        end


        function setGoal = setpoint_js(self)
            test = self.measured_js(true, false);
            setGoal = test(1,:);
        end

        % enter a [1x4] matrix ("goals" parameters) with the desired
        % rotations for the servos.
        function servo_js(self, goals)
            self.writeTime(0.1);
            % Set the finalGoals for if/when goal_js is called
            self.finalGoals = goals;
            goals = mod(round(goals .* DX_XM430_W350.TICKS_PER_DEG + DX_XM430_W350.TICK_POS_OFFSET), DX_XM430_W350.TICKS_PER_ROT);
            self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.GOAL_POSITION, goals);
        end

        % Sends the joints to the desired positions over the desired amount
        % of time
        % goals [1x4 doubl] - desired angles of the joints (in degrees)
        function interpolate_jp(self, goals, time)
            % Set the finalGoals for if/when goal_js is called
            self.finalGoals = goals; 
            self.writeTime(time/1000); % Convert time to seconds for writeTime
            self.writeMotorState(true);
            self.writeJoints(goals);
        end

        function finalGoals = goal_js(self)
            finalGoals = self.finalGoals;
        end
        
        % Calculate transformation matrix for the given dh row
        function T = dh2mat(self,dhRow)
            % Extract parameters from the dh row
            theta = dhRow(1);
            d = dhRow(2);
            a = dhRow(3);
            alpha = dhRow(4);
            
            % Plug in the values
            T = [cos(theta) -sin(theta)*cos(alpha) sin(theta)*sin(alpha) a*cos(theta);
                sin(theta) cos(theta)*cos(alpha) -cos(theta)*sin(alpha) a*sin(theta);
                0 sin(alpha) cos(alpha) d;
                0 0 0 1;];
        end
        
    
        function result = dh2fk(self, dhTable, T0_1)
            result = T0_1;
            T = sym(zeros(4, 4, height(dhTable)));
            for i = 1:height(dhTable)
                mat = self.dh2mat(dhTable(i,:)); % Calculate matrix for current dh row
                result = result * mat; % post multiply
                T(:, :, i+1) = result; % Save transformation from 0 to i
            end
            T(:,:,1) = T0_1;
            self.interT.updateT(T);

        end

        function result = fk3001(~,input)
            input = deg2rad(input);
            result = symDhTable(input(1, 1), input(1, 2), input(1, 3), input(1, 4));
        end
        
        % Return transformation matrices for the goal, setpoint, and
        % measured positions.
        function evaluation = goal_cp(self)
            evaluation = self.fk3001(self.goal_js());
        end

        function evaluation = setpoint_cp(self)
            evaluation = self.fk3001(self.setpoint_js());
        end

        function evaluation = measured_cp(self)
            position = self.measured_js(true, false);
            evaluation = self.fk3001(position(1, :));
        end
        
        % Update interT for use in other calculations
        function updateT(self, q)
            syms t1 t2 t3 t4
            self.interT.updateT(subs(self.interT.tMatrices,[t1,t2,t3,t4],q));
        end

        % Get the XYZ values of a specified intermediate transformation
        % matrix
        % matLocD - The layer value of the desired matrix from the 3D
        % intermediate matrix
        function [r1Val, r2Val, r3Val] = getInterTPoint(self, matLocD)
            r1Val = self.interT.get(1,4,matLocD);
            r2Val = self.interT.get(2,4,matLocD);
            r3Val = self.interT.get(3,4,matLocD);
        end
        
        % Get the joint angles for a desired task space position.
        % tsv - task space vector representing the desired position and
        % wrist angle. [x y z alpha]

        %  40 < x < 300 
        %  -150 y < 150
        % 12 < z < 300
        function result = ik3001(self, tsv, prevAngles)
            % Todo: change so that the calculation only has to be done once
            % symbolically and then you can just fill in x y and z? Need to
            % recalculate only when wristAlpha changes?

%             result = zeros(16, 4);
            if tsv(1) <= 80 || tsv(1) >= 270 || tsv(2) <= -180 || tsv(2) >= 180 || tsv(3) < 12 || tsv(3) > 300
                msg = 'end effector out of bounds';
                error(msg);
            end

            allSolutions = [];

            wristAlpha = deg2rad(tsv(4));
            x_c = tsv(1);
            y_c = tsv(2);
            z_c = tsv(3);

            L2 = 130.2305648;
            d1 = 96.326;
            
            offset = atan(24/128);
            
            B = x_c/sqrt(x_c^2 + y_c^2);
            A = sqrt(1 - B^2);
            t1s = [atan2(A, B), atan2(-A, B)];

            for i = 1:2
                t1 = t1s(i);
                rad2deg(t1)


                x_4 = x_c - cos(t1)*cos(wristAlpha)*133.4;
                y_4 = y_c - sin(t1)*cos(wristAlpha)*133.4;
                z_4 = z_c + sin(wristAlpha)*133.4;
    
                wLen = sqrt(x_4^2 + y_4^2 + (z_4 - d1)^2)
                
                C = ((L2^2 + 124^2 - wLen^2)/(2*L2*124));
                if C^2 > 1
                    continue
                end
                D = sqrt(1 - C^2);
    
                t3 = [atan2(C, D) + offset, atan2(C, -D) + offset];
    
                E = (L2^2 + wLen^2 - 124^2)/(2*L2*wLen);
                if E^2 > 1
                    continue
                end
                F = sqrt(1 - E^2);
                alphaC = sqrt(x_4^2 + y_4^2)/wLen;
                alphaD = sqrt(1 - alphaC^2);
    
                alpha = [atan2(alphaC, alphaD) - offset, atan2(alphaC, -alphaD) - offset];
                beta = [atan2(F, E) atan2(-F, E)];
    
                
                t2 = [alpha(1) - beta(1), alpha(1) - beta(2), alpha(2) - beta(1), alpha(2) - beta(2)];
    %             prevResult = rad2deg([t1 t2 t3])
                count = 1;
                
                for j = 1:size(t2, 2)
                    for k = 1:size(t3, 2)
                        t4 = wristAlpha - t2(j) - t3(k);
                        possibleResult = [t1 t2(j) t3(k) t4];
                        if self.isValid(possibleResult)
                            possibleResult = rad2deg(possibleResult);
                            T = self.fk3001(possibleResult);
                            pos = transpose(T(1:3, 4));
                            totalError = norm(pos - tsv(1, 1:3))
                            if totalError < 10
%                                 result = possibleResult;
                                    allSolutions(count, :) = [possibleResult sum(abs(possibleResult - prevAngles))];
                                    count = count + 1;
                                
                            end
                        end
                    end
                end
                
            end

            minTotalError = 999999;
            finalSolution = allSolutions(1, 1:4);
            for l = 1:size(allSolutions, 1)
                if allSolutions(l, 5) < minTotalError
                    minTotalError = allSolutions(l, 5);
                    finalSolution = allSolutions(l, 1:4);
                end
            end

            result = finalSolution;

        end

        function result = isValid(self, jointValues)
            for i = 1:size(jointValues, 2)
                if abs(jointValues(i)) > (pi/2)
                    result = false;
                    return
                end
            end
            result = true;
        end

   
        function result = oldfk3001(self,input)
            input = deg2rad(input);
            syms t1 t2 t3 t4;
            dhTable = [ t1,10.25,0,-(pi/2);
                        t2+deg2rad(-79.38),0,130.23,0;
                        t3+deg2rad(79.38),0,124,0;
                        t4, 0, 133.4,0];
            T0_1 = [0,86.076,0,0];
            T0_1 = self.dh2mat(T0_1);
            generic = self.dh2fk(dhTable, T0_1);
            result = eval(subs(generic,[t1,t2,t3,t4],input));
%             generic([t1,t2,t3,t4]) = matlabFunction(generic);
%             result = eval(generic(input(1), input(2), input(3), input(4)));
%             toc
        end

        % Send the robot joints through a series of positions based on
        % trajectory generation path.
        % cofs - 4x4 Matrix of coefficients for motion constraint
        % moveTime - The amount of time the motion should take
        % Returns lists of joint angles and times
        function [qs, times] = run_trajectory(self, cofs, moveTime, isJointSpace)
            isCubic = false;
            if size(cofs, 1) == 4
                isCubic = true;
            end

            times = []
            qs = []
            q = zeros(1,4);
            prevAngles = [0 0 0 0];
            tic
            while toc < moveTime
                timeVal = toc;
                times(end + 1) = timeVal;
              if isJointSpace
                for i = 1:4   % if joint space
                    if isCubic
                        q(i) = cofs(1, i) + cofs(2, i)*timeVal + cofs(3, i)*timeVal^2 + cofs(4, i)*timeVal^3;
                    else
                        q(i) = cofs(1, i) + cofs(2, i)*timeVal + cofs(3, i)*timeVal^2 + cofs(4, i)*timeVal^3 + cofs(5, i)*timeVal^4 + cofs(6, i)*timeVal^5;
                    end
                end
              else
                  a = zeros(1,4); % An extra 0 is added at the end for alpha
                for i = 1:3  % if task space
                    if isCubic
                        a(i) = [cofs(1, i) + cofs(2, i)*timeVal + cofs(3, i)*timeVal^2 + cofs(4, i)*timeVal^3];
                    else
                        a(i) = [cofs(1, i) + cofs(2, i)*timeVal + cofs(3, i)*timeVal^2 + cofs(4, i)*timeVal^3 + cofs(5, i)*timeVal^4 + cofs(6, i)*timeVal^5];
                    end
                end
               q = self.ik3001(a, self.setpoint_js());
              end
                qs(end + 1, :) = q;
                
                self.servo_js([q(1), q(2), q(3), q(4)]);
%                 pause(0.1);
            end
        end
       
    end % end methods

end % end class 
