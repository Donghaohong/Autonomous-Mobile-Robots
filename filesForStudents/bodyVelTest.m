function[dataStore] = bodyVelTest(Robot,maxTime)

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

SetFwdVelAngVelCreate(Robot, 0,0);
tic

epsilon = 0.1;

while toc < maxTime

    [noRobotCount,dataStore]=readStoreSensorData(Robot,noRobotCount,dataStore);

    if isempty(dataStore.truthPose)
        continue;
    end

    theta = dataStore.truthPose(end,3);

    vB = [1; 1];

    c = cos(theta);
    s = sin(theta);

    R_IB = [ c, -s;
             s,  c];

    vI = R_IB * vB;

    [cmdV, cmdW] = feedbackLin(vI(1), vI(2), theta, epsilon);

    wheel2Center = 0.13;
    maxV = 0.4;

    [cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);

    if noRobotCount >= 3
        SetFwdVelAngVelCreate(Robot, 0,0);
    else
        SetFwdVelAngVelCreate(Robot, cmdV, cmdW );
    end
    
%     pause(0.1);
end

SetFwdVelAngVelCreate(Robot, 0,0 );

