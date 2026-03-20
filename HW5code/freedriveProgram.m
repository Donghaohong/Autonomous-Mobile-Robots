function[dataStore] = freedriveProgram(Robot,maxTime)
% freedriveProgram: example program to manually drive iRobot Create
% Reads data from sensors, sends robot commands, and saves a datalog.
% 
%   dataStore = freedriveProgram(Robot,maxTime) 
% 
%   INPUTS
%       Robot       Robot structure (created by CreatePiInit)
%       maxTime     max time to run program (in seconds)
% 
%   OUTPUTS
%       dataStore   struct containing logged data
% 
%   Cornell University
%   AMR: Autonomous Mobile Robots
%   Lab #3
%   Modified by Liran 2021, Amy 2023

% Set unspecified inputs
if nargin < 1
    disp('ERROR: Robot input not provided');
    return;
elseif nargin < 2
    maxTime = 500;
end

% Call up manual drive GUI
h = driveArrows(Robot);

% declare datastore as a global variable so it can be accessed from the
% workspace even if the program is stopped
global dataStore;

% initialize datalog struct (customize according to needs)
dataStore = struct('truthPose', [],...
                   'odometry', [], ...
                   'rsdepth', [], ...
                   'bump', [], ...
                   'beacon', []);
               
noRobotCount = 0;

%% ===== Occupancy grid settings =====
NumCellsX = 16;                 % try 25 or 50
NumCellsY = 28;
boundaryX = [-3.5 3.5];
boundaryY = [-2.5 2.5];

updateEvery = 10;               % update map every N loops (10*0.1s ~ 1s)
iter = 0;

% Create one figure for real-time plots (Depth + Bump)
figMap = figure('Name','Real-time Occupancy Grids','NumberTitle','off');

subplot(1,2,1);
hImgDepth = imagesc(boundaryX, boundaryY, 0.5*ones(NumCellsY,NumCellsX));
axis equal tight;
set(gca,'YDir','normal');
colormap(flipud(gray)); colorbar; caxis([0 1]);
title('Depth Occupancy (real-time)');
xlabel('x (m)'); ylabel('y (m)');
hold on;
hTraj = plot(nan,nan,'r-','LineWidth',1); % trajectory overlay (in grid coords)
hold off;

subplot(1,2,2);
hImgBump = imagesc(boundaryX, boundaryY, 0.5*ones(NumCellsY,NumCellsX));
axis equal tight;
set(gca,'YDir','normal');
colormap(flipud(gray)); colorbar; caxis([0 1]);
title('Bump Occupancy (real-time)');
xlabel('x (m)'); ylabel('y (m)');
hold on;
hTrajBump = plot(nan,nan,'r-','LineWidth',1);
hold off;

tic
while toc<maxTime
    
    % Read and Store Sensore Data
    [noRobotCount,dataStore]=readStoreSensorData(Robot,noRobotCount,dataStore);
    
    % Update Occupancy Grids Here with logOddsBump.m or logOddsDepth.m 
    iter = iter + 1;

    if ~isempty(dataStore.truthPose) && size(dataStore.truthPose,1) >= 2
        if mod(iter, updateEvery) == 0

            % Compute log-odds maps from currently logged data
            Lbump  = logOddsBump(dataStore.truthPose, dataStore.bump, ...
                                 NumCellsX, NumCellsY, boundaryX, boundaryY);

            Ldepth = logOddsDepth(dataStore.truthPose, dataStore.rsdepth, ...
                                  NumCellsX, NumCellsY, boundaryX, boundaryY);

            % Convert log-odds to occupancy probability for visualization
            Pbump  = 1 ./ (1 + exp(-Lbump));
            Pdepth = 1 ./ (1 + exp(-Ldepth));

            % Plot Occupancy Grid and robot trajectory in real time 
            if isvalid(figMap)
                % Depth subplot
                subplot(1,2,1);
                set(hImgDepth,'CData',Pdepth);
                xlim(boundaryX); ylim(boundaryY); set(gca,'YDir','normal');
                xw = dataStore.truthPose(:,2);
                yw = dataStore.truthPose(:,3);
                set(hTraj,'XData',xw,'YData',yw);
                title(sprintf('Depth Occupancy (t=%.1f s)', dataStore.truthPose(end,1)));
                
                % Bump subplot
                subplot(1,2,2);
                set(hImgBump,'CData',Pbump);
                xlim(boundaryX); ylim(boundaryY); set(gca,'YDir','normal');
                set(hTrajBump,'XData',xw,'YData',yw);
                title(sprintf('Bump Occupancy (t=%.1f s)', dataStore.truthPose(end,1)));

                drawnow limitrate;
            end
        end
    end
    
    % Make sure that the GUI for keyboard contorl is in focus
    figure(h);
    
    pause(0.1);
end

% set forward and angular velocity to zero (stop robot) before exiting the function
SetFwdVelAngVelCreate(Robot, 0,0 );
end

