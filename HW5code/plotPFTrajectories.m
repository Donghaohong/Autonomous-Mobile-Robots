% Plot best particle trajectory + 5 additional particle trajectories + truth

figure; hold on; axis equal; grid on;

% ---------- load map ----------
tmp = load('cornerMap.mat');
fn = fieldnames(tmp);
map = [];
for i = 1:numel(fn)
    v = tmp.(fn{i});
    if isnumeric(v) && size(v,2) == 4
        map = double(v);
        break;
    end
end

if isempty(map)
    error('Could not find map data in cornerMap.mat');
end

% ---------- plot map walls ----------
hWall = gobjects(size(map,1),1);
for i = 1:size(map,1)
    hWall(i) = plot([map(i,1), map(i,3)], [map(i,2), map(i,4)], ...
        'k-', 'LineWidth', 2);
end

% ---------- best particle trajectory ----------
T = length(dataStore.particlesWeighted);
bestTraj = nan(T,2);

for t = 1:T
    P = dataStore.particlesWeighted{t};   % N x 4 = [x y theta w]
    [~, idxBest] = max(P(:,4));
    bestTraj(t,:) = P(idxBest,1:2);
end

hBest = plot(bestTraj(:,1), bestTraj(:,2), 'r-', 'LineWidth', 2);

% ---------- 5 additional particle trajectories ----------
numExtra = 5;
colors = lines(numExtra);
hExtra = gobjects(numExtra,1);

for j = 1:numExtra
    traj = nan(length(dataStore.particles), 2);
    for t = 1:length(dataStore.particles)
        P = dataStore.particles{t};   % resampled particles
        if size(P,1) >= j
            traj(t,:) = P(j,1:2);
        end
    end
    hExtra(j) = plot(traj(:,1), traj(:,2), '--', ...
        'Color', colors(j,:), 'LineWidth', 1.5);
end

% ---------- true trajectory ----------
truth = dataStore.truthPose(:,2:3);
hTruth = plot(truth(:,1), truth(:,2), 'b-', 'LineWidth', 2);

xlabel('x');
ylabel('y');
title('Best Particle Trajectory, 5 Additional Particle Trajectories, and Truth');

legend([hWall(1), hBest, hExtra(1), hExtra(2), hExtra(3), hExtra(4), hExtra(5), hTruth], ...
       {'Map walls', 'Best particle trajectory', ...
        'Particle trajectory 1', 'Particle trajectory 2', ...
        'Particle trajectory 3', 'Particle trajectory 4', ...
        'Particle trajectory 5', 'True trajectory'}, ...
       'Location', 'bestoutside');

hold off;