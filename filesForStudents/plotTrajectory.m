function plotTrajectory(titleStr)

global dataStore

if nargin < 1
    titleStr = 'Robot Trajectory';
end

if isempty(dataStore) || isempty(dataStore.truthPose)
    warning('No trajectory data to plot.');
    return;
end

figure
plot(dataStore.truthPose(:,2), dataStore.truthPose(:,3), ...
     'b-', 'LineWidth', 1.5)
axis equal
grid on
xlabel('x (m)')
ylabel('y (m)')
title(titleStr)

hold on
plot(dataStore.truthPose(1,2), dataStore.truthPose(1,3), 'go', ...
     'MarkerSize', 8, 'LineWidth', 2)
plot(dataStore.truthPose(end,2), dataStore.truthPose(end,3), 'ro', ...
     'MarkerSize', 8, 'LineWidth', 2)
legend('Trajectory','Start','End')

end
