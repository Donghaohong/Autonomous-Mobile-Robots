%% 2.1(a) Plot expected vs actual distance & angle for OpenLoopControl.m
% Assumes poseData is available in workspace and is at least 12x3.

% Use only the original 11 segments: rows 1..12
P = poseData(1:12, :);   % [x, y, theta]
N = size(P,1) - 1;       % number of segments = 11

% --- helper: wrap angle to (-pi, pi]
wrap = @(a) atan2(sin(a), cos(a));

% --- compute ACTUAL per-segment distance and angle change
dx = P(2:end,1) - P(1:end-1,1);
dy = P(2:end,2) - P(1:end-1,2);
d_act = sqrt(dx.^2 + dy.^2);

dth_raw = P(2:end,3) - P(1:end-1,3);
dth_act = arrayfun(wrap, dth_raw);

% --- compute EXPECTED per-segment distance and angle change (from code)
d_exp = zeros(N,1);
d_exp(1:5) = 0.5;             % segments 1-3 TravelDist(0.5), 4-5 vT=0.5
% segments 6-11 are pure turns => expected distance 0

dth_exp = zeros(N,1);
dth_exp(6:9) = pi/2;          % TurnCreate(..., 90 deg) for segments 6-9
dth_exp(10)  = 0.2 * 8;        % omega*T for segment 10
dth_exp(11)  = 0.5 * 4;        % omega*T for segment 11

% --- plotting setup
k = 1:N;
C = lines(N);                 % N distinct colors

% ========== Figure 1: Distance traveled ==========
figure; hold on; grid on;
for i = 1:N
    % short horizontal segment for expected (dashed) and actual (solid)
    plot([i-0.35, i+0.35], [d_exp(i), d_exp(i)], '--', 'Color', C(i,:), 'LineWidth', 1.6);
    plot([i-0.35, i+0.35], [d_act(i), d_act(i)], '-',  'Color', C(i,:), 'LineWidth', 1.6);
end
xlabel('Segment index k');
ylabel('Distance traveled (m)');
title('Expected vs Actual Distance Traveled (OpenLoopControl segments)');
legend({'Expected (dashed)','Actual (solid)'}, 'Location','best');

% ========== Figure 2: Angle turned ==========
figure; hold on; grid on;
for i = 1:N
    plot([i-0.35, i+0.35], [dth_exp(i), dth_exp(i)], '--', 'Color', C(i,:), 'LineWidth', 1.6);
    plot([i-0.35, i+0.35], [dth_act(i), dth_act(i)], '-',  'Color', C(i,:), 'LineWidth', 1.6);
end
xlabel('Segment index k');
ylabel('Angle turned \Delta\theta (rad)');
title('Expected vs Actual Angle Turned (OpenLoopControl segments)');
legend({'Expected (dashed)','Actual (solid)'}, 'Location','best');

% Optional: print the numbers for reference
T = table(k(:), d_exp, d_act, d_act-d_exp, dth_exp, dth_act, wrap(dth_act-dth_exp), ...
    'VariableNames', {'k','d_exp','d_act','d_err','dth_exp','dth_act','dth_err'});
disp(T);
