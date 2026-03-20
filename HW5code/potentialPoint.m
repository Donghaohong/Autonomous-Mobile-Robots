 function [U, U_grad] = potentialPoint(map, goal, c_att, c_rep, Q, point)
%       INPUTS:
%       map         map of the environment defined by circles. First row is the map boundary.
%                   k x 3 matrix [x_center y_center radius]
%       goal        goal point
%                   1 x 2 array [x_goal y_goal]
%       c_att       scaling factor for the atractive force (potential fun).
%       c_rep       scaling factor for the repulsive force (potential fun).
%       Q           influence range of the obstacles (real number)
%       point       a point to be evaluated [x, y],i.e., the center location of the robot

%       OUTPUTS:
%       U           Potential value at point
%       U_grad      1 x 2 array [gradient-x gradient-y] gradient of the potential function at point
    point = point(:);
    goal  = goal(:);

    if numel(point) ~= 2 || numel(goal) ~= 2
        error('point and goal must each contain 2 elements.');
    end

    if size(map,2) ~= 3
        error('map must be k x 3, with rows [x_center y_center radius].');
    end

    diff_goal = point - goal;
    U_att = 0.5 * c_att * (diff_goal' * diff_goal);
    grad_att = c_att * diff_goal;

    U = U_att;
    grad_total = grad_att;

    eps_rho = 1e-6;

    for i = 2:size(map,1)
        c = map(i,1:2).';
        r = map(i,3);

        vec = point - c;
        dist = norm(vec);

        if dist > eps_rho
            rho = dist - r;       
            grad_rho = vec / dist; 
        else
            rho = -r;
            grad_rho = [0;0];
        end

        if rho > Q
            continue;
        end

        if rho <= eps_rho
            rho_eff = eps_rho;
        else
            rho_eff = rho;
        end

        U_rep = 0.5 * c_rep * (1/rho_eff - 1/Q)^2;
        grad_rep = c_rep * (1/Q - 1/rho_eff) * (1/rho_eff^2) * grad_rho;

        U = U + U_rep;
        grad_total = grad_total + grad_rep;
    end

    U_grad = grad_total(:).';
end

function [U_rep, grad_rep] = repulsiveContribution(rho, grad_rho, c_rep, Q, eps_rho)

    if rho > Q
        U_rep = 0;
        grad_rep = [0;0];
        return;
    end

    if rho <= eps_rho
        rho_eff = eps_rho;
    else
        rho_eff = rho;
    end

    U_rep = 0.5 * c_rep * (1/rho_eff - 1/Q)^2;

    grad_rep = c_rep * (1/Q - 1/rho_eff) * (1/rho_eff^2) * grad_rho;
    grad_rep = grad_rep(:).';
end

