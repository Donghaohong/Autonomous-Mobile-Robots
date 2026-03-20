function [L, P] = plotDepthMapOffline(dataStore, NumCellsX, NumCellsY, boundaryX, boundaryY, mapFile)
% plotDepthMapOffline
% Offline plotting helper:
%   - Calls logOddsDepth(...) to compute final log-odds grid L
%   - Converts L -> occupancy probability P
%   - Plots P with axes in meters (boundaryX/boundaryY)
%   - Overlays robot trajectory from dataStore.truthPose
%   - Overlays walls from a map text file (e.g., lab2_map_2026.txt)
%
% Usage:
%   load('run1.mat'); % contains dataStore
%   [L,P] = plotDepthMapOffline(dataStore, 16, 28, [-3.5 3.5], [-2.5 2.5], 'lab2_map_2026.txt');

    if nargin < 6
        mapFile = '';
    end

    % --- Basic checks ---
    assert(isstruct(dataStore), 'dataStore must be a struct.');
    assert(isfield(dataStore,'truthPose') && ~isempty(dataStore.truthPose), 'dataStore.truthPose is missing/empty.');
    assert(isfield(dataStore,'rsdepth')   && ~isempty(dataStore.rsdepth),   'dataStore.rsdepth is missing/empty.');
    assert(numel(boundaryX)==2 && numel(boundaryY)==2, 'boundaryX/boundaryY must be 1x2 [min max].');

    truthPose = dataStore.truthPose;
    rsdepth   = dataStore.rsdepth;

    % --- 1) Compute log-odds using YOUR existing code (do not modify it) ---
    L = logOddsDepth(truthPose, rsdepth, NumCellsX, NumCellsY, boundaryX, boundaryY);

    % --- 2) Convert to probability for visualization ---
    P = 1 ./ (1 + exp(-L));

    % --- 3) Plot occupancy probability in meters ---
    figure('Name','Depth Occupancy (offline)','NumberTitle','off');
    imagesc(boundaryX, boundaryY, P);  % IMPORTANT: axes in meters
    axis equal tight;
    set(gca,'YDir','normal');
    colormap(flipud(gray)); colorbar; caxis([0 1]);
    xlabel('x (m)'); ylabel('y (m)');
    title(sprintf('Depth Occupancy (%dx%d) @ final t=%.2f s', NumCellsX, NumCellsY, truthPose(end,1)));
    hold on;

    % --- 4) Plot walls from map file ---
    if ~isempty(mapFile) && exist(mapFile,'file') == 2
        walls = readWallsFromTxt(mapFile);
        for i = 1:size(walls,1)
            plot(walls(i,[1 3]), walls(i,[2 4]), 'y-', 'LineWidth', 3);
        end
    end

    % --- 5) Overlay robot trajectory ---
    plot(truthPose(:,2), truthPose(:,3), 'r-', 'LineWidth', 1);
    plot(truthPose(end,2), truthPose(end,3), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 5);

    hold off;
end


function walls = readWallsFromTxt(filename)
% readWallsFromTxt  Parse lines like: "wall x1 y1 x2 y2"
% Returns: N x 4 matrix [x1 y1 x2 y2]
    walls = [];
    fid = fopen(filename,'r');
    if fid < 0
        return;
    end

    while true
        tline = fgetl(fid);
        if ~ischar(tline), break; end
        tline = strtrim(tline);
        if isempty(tline), continue; end

        if startsWith(tline, 'wall')
            nums = sscanf(tline, 'wall %f %f %f %f');
            if numel(nums) == 4
                walls(end+1,:) = nums(:)'; %#ok<AGROW>
            end
        end
    end

    fclose(fid);
end