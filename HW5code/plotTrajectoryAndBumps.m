global dataStore

xmin = -2.5; xmax = 2.5;
ymin = -2.5; ymax = 2.5;

tp = dataStore.truthPose;   % [t x y theta]
b  = dataStore.bump;        % [t BR BL DR DL DC BF]

tPose = tp(:,1);
tBump = b(:,1);

xPose = tp(:,2);
yPose = tp(:,3);

figure; hold on; grid on; axis equal;
plot([xmin xmax xmax xmin xmin], [ymin ymin ymax ymax ymin], 'k-', 'LineWidth', 2);
plot(xPose, yPose, 'b-', 'LineWidth', 1.5);

bumped = (b(:,2) | b(:,3) | b(:,7));

bumpEdgeIdx = find( bumped & ~[false; bumped(1:end-1)] );

bumpTimes = tBump(bumpEdgeIdx);
poseIdx = arrayfun(@(tb) find(abs(tPose - tb) == min(abs(tPose - tb)), 1, 'first'), bumpTimes);

plot(xPose(poseIdx), yPose(poseIdx), 'r*', 'MarkerSize', 7);

xlabel('x (m)'); ylabel('y (m)');
title('Map Boundary, Robot Trajectory, and Bump Trigger Locations');
legend('Boundary','Trajectory','Bump triggers');
