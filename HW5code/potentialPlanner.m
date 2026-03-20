function [dataStore] = potentialPlanner(Robot, maxTime)
% potentialPlanner
% Potential-field controller for Create simulator

if nargin < 1
    disp('ERROR: TCP/IP port object not provided.');
    return;
elseif nargin < 2
    maxTime = 200;
end

try
    CreatePort = Robot.CreatePort;
catch
    CreatePort = Robot;
end

global dataStore;

dataStore = struct('truthPose', [], ...
                   'odometry', [], ...
                   'rsdepth', [], ...
                   'bump', [], ...
                   'beacon', []);

disp('*** potentialPlanner is running ***')

noRobotCount = 0;

% ---------------- goal ----------------
goal = [0 0];

% ---------------- sphere-world approximation ----------------
map = [ ...
     2.500  -2.520   0.735;
     0.026   2.990   1.402;
    -2.974  -2.000   1.433
];

% ---------------- potential parameters ----------------
c_att = 5;
c_rep = 1;
Q = 0.8;

% ---------------- control parameters ----------------
k_v = 0.25;
k_w = 1.5;

v_max = 0.20;
w_max = 1.5;

goal_tol = 0.15;

tic
SetFwdVelAngVelCreate(Robot, 0, 0);

while toc < maxTime

    [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

    if isempty(dataStore.truthPose)
        SetFwdVelAngVelCreate(Robot, 0, 0);
        pause(0.05);
        continue;
    end

    % current pose from truthPose = [t x y theta]
    x = dataStore.truthPose(end, 2);
    y = dataStore.truthPose(end, 3);
    th = dataStore.truthPose(end, 4);

    p = [x y];

    % stop if near goal
    if norm(p - goal) < goal_tol
        SetFwdVelAngVelCreate(Robot, 0, 0);
        disp('Reached goal.')
        break;
    end

    % compute potential gradient
    [~, U_grad] = potentialPoint(map, goal, c_att, c_rep, Q, p);

    d = -U_grad(:);   % desired direction = negative gradient
    dnorm = norm(d);

    if dnorm < 1e-8
        SetFwdVelAngVelCreate(Robot, 0, 0);
        disp('Gradient too small, stopping.')
        break;
    end

    desired_heading = atan2(d(2), d(1));
    heading_error = atan2(sin(desired_heading - th), cos(desired_heading - th));

    % differential-drive control
    cmdV = k_v * dnorm * max(0, cos(heading_error));
    cmdW = k_w * heading_error;

    % saturate
    cmdV = min(cmdV, v_max);
    cmdW = max(min(cmdW, w_max), -w_max);

    if noRobotCount >= 3
        SetFwdVelAngVelCreate(Robot, 0, 0);
    else
        SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
    end

    pause(0.05);
end

SetFwdVelAngVelCreate(Robot, 0, 0);
end