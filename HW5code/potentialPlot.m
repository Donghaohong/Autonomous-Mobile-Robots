function [Ugrid, Ux, Uy] = potentialPlot(map, goal, c_att, c_rep, Q, X, Y)
% Calls potentialPoint.m over a grid of (x,y) points and plots the
% resulting potential field.
%
% INPUTS:
%   map         k x 3 matrix [x_center y_center radius]
%   goal        1 x 2 goal point [x_goal y_goal]
%   c_att       attractive scaling factor
%   c_rep       repulsive scaling factor
%   Q           obstacle influence range
%   X, Y        meshgrid arrays defining the points to evaluate
%
% OUTPUTS:
%   Ugrid       matrix of potential values at the grid points
%   Ux          matrix of dU/dx values
%   Uy          matrix of dU/dy values


    if ~isequal(size(X), size(Y))
        error('X and Y must have the same size.');
    end

    Ugrid = zeros(size(X));
    Ux = zeros(size(X));
    Uy = zeros(size(X));

    for i = 1:size(X,1)
        for j = 1:size(X,2)
            pt = [X(i,j), Y(i,j)];
            [U, U_grad] = potentialPoint(map, goal, c_att, c_rep, Q, pt);

            Ugrid(i,j) = U;
            Ux(i,j) = U_grad(1);
            Uy(i,j) = U_grad(2);
        end
    end

    figure;
    surf(X, Y, Ugrid);
    shading interp;
    colorbar;
    xlabel('x');
    ylabel('y');
    zlabel('Potential');
    title('Potential Field');
end