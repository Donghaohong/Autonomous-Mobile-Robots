function TestSphereWorldPot(map, goal, c_att, c_rep, Q, points)
% TESTSPHEREWORLD
% Test function for MAE 4180/5180 CS 3758, Homework 6. 
% Plots the potential field.
%
%       INPUTS:
%           map         map of the environment defined by circles.
%                       k x 3 matrix [x_center y_center radius]
%           goal        goal point
%                       1 x 2 array [x_goal y_goal]
%           c_att       scaling factor for the attractive force (potential fun).
%           c_rep       scaling factor for the repulsive force (potential fun).
%           Q           influence range of the obstacles (real number)
%           points      list of points to be evaluate
%                       n x 2 matrix [x, y]
%
%                       
%       OUTPUTS:
%           none
%       Figures Created:
%           Figure 1    Potential field 
%
% Autonomous Mobile Robots
% 

%~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
%       POTENTIAL FUNCTION
%~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

% STUDENTS: Call the function potentialPlot to generate the potential field
% plot in the specified points

xVals = unique(points(:,1));
yVals = unique(points(:,2));

[X,Y] = meshgrid(xVals, yVals);

potentialPlot(map, goal, c_att, c_rep, Q, X, Y);

%END
end

