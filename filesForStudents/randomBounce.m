function [dataStore] = randomBounce(Robot, maxTime)

if nargin < 1
    disp('ERROR: TCP/IP port object not provided.');
    return;
elseif nargin < 2
    maxTime = 120;
end

global dataStore;
dataStore = struct('truthPose', [], ...
                   'odometry', [], ...
                   'rsdepth', [], ...
                   'bump', [], ...
                   'beacon', []);

noRobotCount = 0;

SetFwdVelAngVelCreate(Robot, 0, 0);
tic

state = 0;

bumped = false;
backstart = [0 0];
turnstart = 0;

targetTurn = deg2rad(30);   
turnDir = -1;               

wheel2Center = 0.13;
maxV = 0.4;

while toc < maxTime

    [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

    if noRobotCount >= 3 || isempty(dataStore.truthPose)
        SetFwdVelAngVelCreate(Robot, 0, 0);
        pause(0.05);
        continue;
    end

    if state == 0
        bumped = false;
        if ~isempty(dataStore.bump)
            BumpRight = dataStore.bump(end, 2);
            BumpLeft  = dataStore.bump(end, 3);
            BumpFront = dataStore.bump(end, 7);
            bumped = (BumpRight || BumpLeft || BumpFront);

            if bumped
                if BumpRight && ~BumpLeft
                    turnDir = +1;  
                elseif BumpLeft && ~BumpRight
                    turnDir = -1;  
                else
                    turnDir = sign(randn);
                    if turnDir == 0
                        turnDir = 1;
                    end
                end
            end
        end
    end

    if bumped && state == 0
        state = 1;
        backstart = dataStore.truthPose(end, 2:3);
        bumped = false;
        SetFwdVelAngVelCreate(Robot, 0, 0);
        pause(0.05);
    end

    if state == 1
        curxy = dataStore.truthPose(end, 2:3);
        distmove = norm(curxy - backstart);

        if distmove >= 0.25
            SetFwdVelAngVelCreate(Robot, 0, 0);
            pause(0.1);

            turnstart = dataStore.truthPose(end, 4);
            targetTurn = deg2rad(15 + 60*rand);  
            state = 2;
        else
            cmdV = -0.2;
            cmdW = 0;
            [cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);
            SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
        end

    elseif state == 2
        curtheta = dataStore.truthPose(end, 4);
        dtheta = atan2(sin(curtheta - turnstart), cos(curtheta - turnstart));

        if abs(dtheta) >= targetTurn
            SetFwdVelAngVelCreate(Robot, 0, 0);
            state = 0;
            pause(0.05);
        else
            cmdV = 0;
            cmdW = turnDir * 0.4;  
            [cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);
            SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
        end

    else
        cmdV = 0.2;
        cmdW = 0;
        [cmdV, cmdW] = limitCmds(cmdV, cmdW, maxV, wheel2Center);
        SetFwdVelAngVelCreate(Robot, cmdV, cmdW);
    end

    pause(0.05);
end

SetFwdVelAngVelCreate(Robot, 0, 0);
end




