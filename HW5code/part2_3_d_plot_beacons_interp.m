function [xyG, validMask] = part2_3_d_plot_beacons_interp(matFile)
% PART2_3_D_PLOT_BEACONS_INTERP  Part 2.3(d): plot detected beacons in global frame
% using pose interpolation to handle timestamp mismatch.
%
% Usage:
%   part2_3_d_plot_beacons_interp
%   part2_3_d_plot_beacons_interp('datastore1_5_d.mat')
%
% Outputs:
%   xyG       Nx2 beacon positions in global frame (meters); NaN rows if out-of-range
%   validMask Nx1 logical, true where interpolation was performed (within pose time range)
%
% Requires:
%   - robot2global.m on MATLAB path
%   - MAT contains variable "dataStore" with fields:
%       dataStore.truthPose (Mx4): [t, x, y, theta]
%       dataStore.beacon    (Nx6): [t, latency, id, x_tag, y_tag, theta_tag]

if nargin < 1 || isempty(matFile)
    matFile = 'datastore1_5_d.mat';
end

S = load(matFile);
if ~isfield(S,'dataStore')
    error('MAT file "%s" does not contain variable "dataStore".', matFile);
end
dataStore = S.dataStore;

% --- Camera offset in robot-fixed frame (meters), from your calibration ---
cam_offset = [0.00645, -0.1285];

% --- Logged data ---
tp = dataStore.truthPose;   % [t, x, y, theta]
bc = dataStore.beacon;      % [t, latency, id, x_tag, y_tag, theta_tag]

t_pose  = tp(:,1);
x_pose  = tp(:,2);
y_pose  = tp(:,3);
th_pose = tp(:,4);

t_bc   = bc(:,1);
tag_id = bc(:,3);
x_tag  = bc(:,4);
y_tag  = bc(:,5);

% --- Prepare theta for safe interpolation (unwrap first) ---
th_unwrap = unwrap(th_pose);

% Only interpolate within pose time range to avoid extrapolation surprises
validMask = (t_bc >= min(t_pose)) & (t_bc <= max(t_pose));

N = size(bc,1);
xyG = nan(N,2);

for i = 1:N
    if ~validMask(i)
        continue; % skip beacons outside pose time range
    end

    % Interpolate robot pose at beacon timestamp
    xb  = interp1(t_pose, x_pose,  t_bc(i), 'linear');
    yb  = interp1(t_pose, y_pose,  t_bc(i), 'linear');
    thb = interp1(t_pose, th_unwrap, t_bc(i), 'linear');

    % Wrap theta back to [-pi, pi]
    thb = atan2(sin(thb), cos(thb));

    pose_b = [xb, yb, thb];

    % Beacon point in robot coordinates:
    % RealSenseTag returns (x_tag, y_tag) in camera frame; we add camera translation.
    xyR = [x_tag(i), y_tag(i)] + cam_offset;

    % Transform robot -> global
    xyG(i,:) = robot2global(pose_b, xyR);
end

% --- Plot ---
figure; hold on; grid on; axis equal;

% Robot trajectory (truth pose)
plot(x_pose, y_pose, 'b-');

% Beacons in global (use a symbol different from bump '*')
scatter(xyG(validMask,1), xyG(validMask,2), 40, 'o', 'filled');

% Optional: annotate tag IDs
for i = 1:N
    if ~validMask(i), continue; end
    text(xyG(i,1), xyG(i,2), sprintf(' %d', tag_id(i)), ...
        'VerticalAlignment','bottom', 'HorizontalAlignment','left');
end

xlabel('x (m)'); ylabel('y (m)');
title('AprilTag Beacons in Global Frame (Pose Interpolation)');
legend('Robot trajectory','Beacons','Location','best');

% Diagnostics (how many beacons were usable)
fprintf('Beacons total: %d, plotted (within pose time range): %d\n', N, nnz(validMask));

end
