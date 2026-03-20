function [dataStore] = visitWaypoints(Robot,maxTime)

if nargin < 1
    disp('ERROR: TCP/IP port object not provided.');
    return;
elseif nargin < 2
    maxTime = 500;
end

try 
    CreatePort=Robot.CreatePort;
catch
    CreatePort = Robot;
end

global dataStore;

dataStore = struct('truthPose', [],...
                   'odometry', [], ...
                   'rsdepth', [], ...
                   'bump', [], ...
                   'beacon', []);

noRobotCount = 0;

epsilon = 0.6;          
closeEnough = 0.5;

wheel2Center = 0.13;
maxV = 0.1;

k = 0.8;

%waypoints = [-1 0; 1 0];

%waypoints = [-3 0; 0 -3; 3 0; 0 3];

waypoints = [-2.4 -1.68; -0.9 0.15; 1.2 0.46];

gotoPt = 1;

SetFwdVelAngVelCreate(Robot, 0,0);
tic
while toc < maxTime

    [noRobotCount,dataStore]=readStoreSensorData(Robot,noRobotCount,dataStore);

    if isempty(dataStore.truthPose)
        continue;
    end    

    pose = dataStore.truthPose(end, 2:4).';

    x = pose(1); 
    y = pose(2); 
    theta = pose(3);

    if gotoPt > size(waypoints,1)
        SetFwdVelAngVelCreate(Robot, 0, 0);
        break;
    end

    goal = waypoints(gotoPt, :).';
    dx = goal(1) - x;
    dy = goal(2) - y;
    dist = sqrt(dx^2 + dy^2);

    if dist < closeEnough
        gotoPt = gotoPt + 1;

        if gotoPt > size(waypoints,1)
            SetFwdVelAngVelCreate(Robot, 0, 0);
            break;
        end

        goal = waypoints(gotoPt, :).';
        dx = goal(1) - x;
        dy = goal(2) - y;
        dist = sqrt(dx^2 + dy^2);
    end

    cmdVx = k * dx;
    cmdVy = k * dy;  

    vxyMax = 0.1;
    vxyNorm = sqrt(cmdVx^2 + cmdVy^2);
    if vxyNorm > vxyMax
        cmdVx = cmdVx / vxyNorm * vxyMax;
        cmdVy = cmdVy / vxyNorm * vxyMax;
    end

    [cmdV, cmdW] = feedbackLin(cmdVx, cmdVy, theta, epsilon);

    [cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);
    
    if noRobotCount >= 3
        SetFwdVelAngVelCreate(Robot, 0,0);
    else
        SetFwdVelAngVelCreate(Robot, cmdV, cmdW );
    end

end

SetFwdVelAngVelCreate(Robot, 0,0 );
