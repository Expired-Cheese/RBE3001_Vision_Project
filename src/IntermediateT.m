classdef IntermediateT < handle
    %INTERMEDIATET Handle class used to update the intermediate matrices in
    % value classes
    %   Use an object of this class to update a property in a value class
    %   without having a function to return the object as a way to update
    %   the property value.
    
    properties
        tMatrices = zeros(4, 4, 5); % Multidimensional matrix containing intermediate HTMs, one per layer
    end
    
    methods
        function self = IntermediateT(interMat)
            %INTERMEDIATET Construct an instance of this class
            %interMat Multidimensional with which to initialize stored matrices
            self.tMatrices = interMat;
        end
        
        function interMat = updateT(self, updateMat)
            %UPDATET Update the intermediate matrices
            %updateMat Matrix with which to update the intermediate matrices
            interMat = updateMat; % Set returned variable
            self.tMatrices = interMat; % Update tMatrices property
        end

        function matAtLoc = get(self, matLocR, matLocC, matLocD)
            %GET Get the intermediate matrix value/s at a specified location
            matAtLoc = self.tMatrices(matLocR, matLocC, matLocD);
        end
    end
end

