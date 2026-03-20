function [xyG, idx_pose, dt] = part2_3_d_plot_beacons(matFile)
% PART2_3_D_PLOT_BEACONS  Part 2.3(d): plot detected beacons in global frame.
%
% Usage:
%   part2_3_d_plot_beacons            % loads 'datastore1_5_d.mat' in cwd
%   part2_3_d_plot_beacons('myrun.mat')
%
% Outputs:
%   xyG      Nx2 beacon positions in global frame (meters)
%   idx_pose Nx1 index of the matched pose sample (nearest timestamp)
%   dt       Nx1 absolute time mismatch |t_pose - t_beacon| (seconds)
%
% Requirements:
%   - robot2global.m must be on the MATLAB path
%   - MAT file contains "dataStore" with:
%       dataStore.truthPose (Mx4): [t, x, y, theta]
%       dataStore.beacon    (Nx6): [t, latency, id, x_tag, y_tag, theta_tag]
%
% Timing mismatch handling:
%   Nearest-neighbor timestamp matching (closest pose timestamp for each beacon).

if nargin < 1 || isempty(matFile)
    matFile = 'datastore1_5_d.mat';
end

S = load(matFile);
if ~isfield(S,'dataStore')
    error('MAT file "%s" does not contain variable "dataStore".', matFile);
end
dataStore = S.dataStore;

% --- Camera position in robot-fixed frame (from calibration; meters) ---
% cam_offset = [x_cam_in_robot, y_cam_in_robot]
cam_offset = [0.00645, -0.1285];

tp = dataStore.truthPose;   % [t, x, y, theta]
bc = dataStore.beacon;      % [t, latency, id, x_tag, y_tag, theta_tag]

t_pose = tp(:,1);
pose   = tp(:,2:4);

t_bc   = bc(:,1);
tag_id = bc(:,3);
x_tag  = bc(:,4);
y_tag  = bc(:,5);

N = size(bc,1);
xyG = nan(N,2);
idx_pose = zeros(N,1);

for i = 1:N
    % Nearest pose timestamp
    [~,k] = min(abs(t_pose - t_bc(i)));
    idx_pose(i) = k;

    % Beacon point in robot coordinates:
    % (assuming sensor axes are aligned; calibration provides translation only)
    xyR = [x_tag(i), y_tag(i)] + cam_offset;

    % Transform robot -> global
    xyG(i,:) = robot2global(pose(k,:), xyR);
end

dt = abs(t_pose(idx_pose) - t_bc);

% --- Plot ---
figure; hold on; grid on; axis equal;
plot(tp(:,2), tp(:,3), 'b-');                    % robot trajectory
scatter(xyG(:,1), xyG(:,2), 40, 'o', 'filled');  % beacons (different symbol than bump '*')

% Optional: annotate tag IDs
for i = 1:N
    text(xyG(i,1), xyG(i,2), sprintf(' %d', tag_id(i)), ...
        'VerticalAlignment','bottom', 'HorizontalAlignment','left');
end

xlabel('x (m)'); ylabel('y (m)');
title('Detected Beacons in Global Frame (nearest pose timestamp)');
legend('Robot trajectory','Beacons','Location','best');

fprintf('Nearest-neighbor time match: mean |dt| = %.3f s, max |dt| = %.3f s\n', mean(dt), max(dt));

end
