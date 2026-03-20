function plotOdom()

clc; close all;

S = load('NoNoise.mat');
datahistory = S.datahistory;

M = cell2mat(datahistory(:,1:4));
xT = M(:,2);
yT = M(:,3);
initPose = M(1,2:4)';

d1 = [];
phi1 = [];

for r = 1:size(datahistory,1)
    block = datahistory{r,5};
    if isempty(block), continue; end

    if iscell(block)
        items = block(:);
    else
        items = {block};
    end

    for i = 1:numel(items)
        s = items{i};
        if ~(ischar(s) || isstring(s)), continue; end
        ss = string(s);

        if contains(ss,"DistanceSensorRoomba")
            v = sscanf(ss,"%f",1);
            if ~isempty(v), d1(end+1) = v; end
        elseif contains(ss,"AngleSensorRoomba")
            v = sscanf(ss,"%f",1);
            if ~isempty(v), phi1(end+1) = v; end
        end
    end
end

N = min(numel(d1), numel(phi1));
d1 = d1(1:N);
phi1 = phi1(1:N);

poseNoNoise = integrateOdom(initPose, d1, phi1);

S2 = load('WithNoise.mat');
datahistory2 = S2.datahistory;

d2 = [];
phi2 = [];

for r = 1:size(datahistory2,1)
    block = datahistory2{r,5};
    if isempty(block), continue; end

    if iscell(block)
        items = block(:);
    else
        items = {block};
    end

    for i = 1:numel(items)
        s = items{i};
        if ~(ischar(s) || isstring(s)), continue; end
        ss = string(s);

        if contains(ss,"DistanceSensorRoomba")
            v = sscanf(ss,"%f",1);
            if ~isempty(v), d2(end+1) = v; end
        elseif contains(ss,"AngleSensorRoomba")
            v = sscanf(ss,"%f",1);
            if ~isempty(v), phi2(end+1) = v; end
        end
    end
end

N2 = min(numel(d2), numel(phi2));
d2 = d2(1:N2);
phi2 = phi2(1:N2);

poseWithNoise = integrateOdom(initPose, d2, phi2);

figure;
plot(xT, yT, 'k', 'LineWidth', 2);
hold on;
plot(poseNoNoise(1,:), poseNoNoise(2,:), 'b', 'LineWidth', 1.5);
plot(poseWithNoise(1,:), poseWithNoise(2,:), 'r', 'LineWidth', 1.5);

plot(xT(1), yT(1), 'ko', 'MarkerSize', 8, 'LineWidth', 2);
plot(xT(end), yT(end), 'kx', 'MarkerSize', 10, 'LineWidth', 2);

plot(poseNoNoise(1,1), poseNoNoise(2,1), 'bo', 'MarkerSize', 8, 'LineWidth', 2);
plot(poseNoNoise(1,end), poseNoNoise(2,end), 'bx', 'MarkerSize', 10, 'LineWidth', 2);

plot(poseWithNoise(1,1), poseWithNoise(2,1), 'ro', 'MarkerSize', 8, 'LineWidth', 2);
plot(poseWithNoise(1,end), poseWithNoise(2,end), 'rx', 'MarkerSize', 10, 'LineWidth', 2);

axis equal; grid on;
xlabel('X');
ylabel('Y');
title('Ground Truth + Dead Reckoning (NoNoise vs WithNoise)');

legend('Truth','NoNoise Odom','WithNoise Odom', ...
       'Truth Start','Truth End', ...
       'NoNoise Start','NoNoise End', ...
       'WithNoise Start','WithNoise End');

end





