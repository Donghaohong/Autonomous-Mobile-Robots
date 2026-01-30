clear; clc; close all;

matFile = 'SimulatorOutputData_1.mat';
load(matFile); 

if ~exist('datahistory','var')
    error('No variable "datahistory" found in %s. Check the MAT file.', matFile);
end

truthPose = [];  
rsdepth   = []; 

for k = 1:size(datahistory,1)
    logCell = datahistory{k,5};
    if isempty(logCell), continue; end

    for i = 1:length(logCell)
        line = logCell{i};

        if contains(line,'OverheadLocalizationCreate')
            lb = strfind(line,'['); rb = strfind(line,']');
            if isempty(lb) || isempty(rb), continue; end
            inside = line(lb(1)+1:rb(1)-1);
            nums = str2num(inside); 
            if numel(nums) >= 3
                truthPose(end+1,:) = nums(1:3);
            end
        end

        if contains(line,'RealSenseDist')
            lb = strfind(line,'['); rb = strfind(line,']');
            if isempty(lb) || isempty(rb), continue; end
            inside = line(lb(1)+1:rb(1)-1);
            nums = str2num(inside); 
            if isempty(nums), continue; end

            if numel(nums) > 1
                depthVec = nums(2:end);
            else
                depthVec = nums;
            end

            rsdepth(end+1,1:numel(depthVec)) = depthVec; 
        end
    end
end

if isempty(truthPose)
    error('Parsed truthPose is empty. No OverheadLocalizationCreate logs found.');
end
if isempty(rsdepth)
    error('Parsed rsdepth is empty. No RealSenseDist logs found.');
end

fprintf('Parsed truthPose: %d x %d\n', size(truthPose,1), size(truthPose,2));
fprintf('Parsed rsdepth  : %d x %d\n', size(rsdepth,1), size(rsdepth,2));

mapFile = 'box_map.txt';

fid = fopen(mapFile,'r');
if fid < 0
    error('Cannot open map file: %s', mapFile);
end

C = textscan(fid, '%s %f %f %f %f', 'CommentStyle','%', 'MultipleDelimsAsOne',true);
fclose(fid);

map = [C{2} C{3} C{4} C{5}];

if isempty(map) || size(map,2) ~= 4
    error('Failed to parse map file %s into N-by-4 [x1 y1 x2 y2].', mapFile);
end

sensorOrigin = [0 0.08];    
fovHalfDeg   = 27;           
K = size(rsdepth,2);         

angles = linspace(fovHalfDeg, -fovHalfDeg, K)' * pi/180;

idx = 20000;   

robotPose = truthPose(idx,:);           
measured  = rsdepth(idx,:)';            

expected = depthPredict(robotPose, map, sensorOrigin, angles);

figure;
plot(expected, 'LineWidth', 2); hold on;
plot(measured, '--', 'LineWidth', 2);
grid on;
legend('Expected (depthPredict)', 'Measured (RSDepth)');
xlabel('Index (left \rightarrow right)');
ylabel('Depth (m)');
title(sprintf('Q4: Expected vs Measured Depth (frame %d)', idx));



