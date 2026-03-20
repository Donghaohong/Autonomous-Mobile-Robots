global dataStore

figure; hold on; axis equal; grid on;

% ---------- draw original rectangular obstacles ----------
plot([1.991 1.991 3.009 3.009 1.991], [-1.990 -3.050 -3.050 -1.990 -1.990], 'k-', 'LineWidth', 1.5);
plot([-0.957 -0.957 1.009 1.009 -0.957], [3.990 1.990 1.990 3.990 3.990], 'k-', 'LineWidth', 1.5);
plot([-1.957 -1.957 -3.991 -3.991 -1.957], [-0.990 -3.010 -3.010 -0.990 -0.990], 'k-', 'LineWidth', 1.5);

% ---------- sphere world approximation ----------
sphereWorld = [ ...
     2.500  -2.520   0.735;
     0.026   2.990   1.402;
    -2.974  -2.000   1.433
];

hSphere = gobjects(size(sphereWorld,1),1);
for i = 1:size(sphereWorld,1)
    hSphere(i) = circle([sphereWorld(i,1), sphereWorld(i,2)], sphereWorld(i,3), 300, 'r-');
    set(hSphere(i), 'LineWidth', 1.2);
end

% ---------- trajectory ----------
truth = dataStore.truthPose(:,2:3);
hTraj = plot(truth(:,1), truth(:,2), 'b-', 'LineWidth', 2);

% ---------- start and goal ----------
hStart = plot(truth(1,1), truth(1,2), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
hGoal  = plot(0, 0, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y');

xlabel('x');
ylabel('y');
title('Create Trajectory with Potential Planner');

legend([hSphere(1), hTraj, hStart, hGoal], ...
       {'Sphere approximation', 'Trajectory', 'Start', 'Goal'}, ...
       'Location', 'bestoutside');

hold off;