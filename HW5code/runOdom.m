function[dataStore] = runOdom(Robot,maxTime)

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

cmdV = 0.34;
cmdW = 0.46;

wheel2Center = 0.13;
maxV = 0.4;
[cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);

bumped = false;

state = 0;
backstart = [0 0];

SetFwdVelAngVelCreate(Robot, 0,0);
tic
while toc < maxTime

    [noRobotCount,dataStore]=readStoreSensorData(Robot,noRobotCount,dataStore);

    if state == 0
        bumped = false;
        BumpRight = dataStore.bump(end, 2);
        BumpLeft  = dataStore.bump(end, 3);
        BumpFront = dataStore.bump(end, 7);
        bumped = BumpRight || BumpLeft || BumpFront;

        if bumped
            backstart = dataStore.truthPose(end, 2:3);
            state = 1;
            SetFwdVelAngVelCreate(Robot, 0, 0);
        else
            SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
        end

    elseif state == 1
        curxy = dataStore.truthPose(end, 2:3);
        distmove = norm(curxy - backstart);

        if distmove >= 1.50
            SetFwdVelAngVelCreate(Robot, 0, 0);
            break;
        else
            vBack = -0.2;
            wBack = 0;

            [vBack, wBack] = limitCmds(vBack, wBack, maxV, wheel2Center);


            if noRobotCount >= 3
                SetFwdVelAngVelCreate(Robot, 0,0);
            else
                SetFwdVelAngVelCreate(Robot, vBack, wBack);
            end
        end
    end
end

SetFwdVelAngVelCreate(Robot, 0,0 );
