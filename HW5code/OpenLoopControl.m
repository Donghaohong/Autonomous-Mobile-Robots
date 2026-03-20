function[poseData] = OpenLoopControl(Robot)
% OpenLoopControl: program to control the iRobot Create and collect pose
% data. The data is collected before and after every motion.
%  
%   poseData = OpenLoopControl(Robot) runs 
% 
%   INPUT
%       RRobot 	 	the robot struct created by CretePiInit
% 
%   OUTPUT
%       poseData    struct containing logged pose data
%
%   Cornell University
%   MAE 5180: Autonomous Mobile Robots
%
% 	Modified: Liran 2023


% declare poseData as a global variable so it can be accessed from the
% workspace even if the program is stopped
global poseData;
global cmdData;

% initialize poseData to current pose 
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[px, py, pt];

% Moving in a straight line
% First using TravelDistCreate, 3 different velocities
TravelDistCreate(Robot, 0.1, 0.5)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

TravelDistCreate(Robot, 0.2, 0.5)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

TravelDistCreate(Robot, 0.4, 0.5)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

% Second using SetFwdVelAngVelCreate, at 2 different velocities
SetFwdVelAngVelCreate(Robot, 0.1,0);
pause(5)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

SetFwdVelAngVelCreate(Robot, 0.5,0);
pause(1)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

% Turning at different angular velocities
% First using turn angle, 4 different velocities
TurnCreate(Robot, 0.05, 90)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

TurnCreate(Robot, 0.1, 90)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

TurnCreate(Robot, 0.2, 90)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

TurnCreate(Robot, 0.3, 90)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

% Second, using SetFwdVelAngVelCreate, at 2 different velocities
SetFwdVelAngVelCreate(Robot, 0,0.2);
pause(8)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];

SetFwdVelAngVelCreate(Robot, 0,0.5)
pause(4)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];


cmdV = 0;
cmdW = -1;
cmdT = 5;
SetFwdVelAngVelCreate(Robot, cmdV,cmdW)
pause(cmdT)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];
cmdData = [cmdV,cmdW,cmdT];

SetFwdVelAngVelCreate(Robot, -0.5,0)
pause(3)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];
cmdData = [cmdData;-0.5,0,3];

SetFwdVelAngVelCreate(Robot, 0.5, 0.5)
pause(4)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];
cmdData = [cmdData;0.5,0.5,4];

SetFwdVelAngVelCreate(Robot, 0.7, 0)
pause(2)
SetFwdVelAngVelCreate(Robot, 0,0)
[px, py, pt] = OpenloopLocalization(Robot);
poseData=[poseData; px, py, pt];
cmdData = [cmdData;0.7,0,2];

end


function [px, py, pt] = OpenloopLocalization(Robot)
    % number of attempts to get localization
    N = 10;
    % returns NaNs if timed out
    px = NaN; py = NaN; pt = NaN;
    while N>0
        try
            [px, py, pt] = OverheadLocalizationCreate(Robot);
            break
        catch
            N = N - 1;
        end
    end
end