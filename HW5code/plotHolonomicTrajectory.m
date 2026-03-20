map = load('hw5Sphere.txt');
goal = [30 40];

% use the parameter set from Problem 4
c_att = 5;
c_rep = 1;
Q = 4;

% starting point
p = [80 55];

% simulation settings
stepSize = 0.2;
maxSteps = 500;
tol = 1.0;  

traj = zeros(maxSteps+1, 2);
traj(1,:) = p;

for k = 1:maxSteps
    [U, U_grad] = potentialPoint(map, goal, c_att, c_rep, Q, p);

    g = U_grad(:)';
    gnorm = norm(g);

    % stop if gradient is very small
    if gnorm < 1e-8
        traj = traj(1:k,:);
        break;
    end

    % move along negative gradient direction
    p = p - stepSize * (g / gnorm);

    traj(k+1,:) = p;

    % stop if close to goal
    if norm(p - goal) < tol
        traj = traj(1:k+1,:);
        break;
    end
end

figure; hold on; axis equal; grid on;

data = load('hw5Sphere.txt');

% boundary
boundary = data(1,:);
hBoundary = circle([boundary(1), boundary(2)], boundary(3), 400, 'k-');
set(hBoundary, 'LineWidth', 2);

% obstacles
obstacles = data(2:end,:);
hObs = gobjects(size(obstacles,1),1);
for i = 1:size(obstacles,1)
    hObs(i) = circle([obstacles(i,1), obstacles(i,2)], obstacles(i,3), 200, 'r-');
    set(hObs(i), 'LineWidth', 1.5);
end

% plot trajectory
hTraj = plot(traj(:,1), traj(:,2), 'b-', 'LineWidth', 2);

% start and goal
hStart = plot(traj(1,1), traj(1,2), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
hGoal  = plot(goal(1), goal(2), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y');

xlabel('x');
ylabel('y');
title('Holonomic Robot Trajectory in Potential Field');

legend([hBoundary, hObs(1), hTraj, hStart, hGoal], ...
       {'Workspace boundary', 'Obstacle', 'Trajectory', 'Start', 'Goal'}, ...
       'Location', 'bestoutside');

hold off;