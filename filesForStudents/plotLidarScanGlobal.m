load('lidarScan.mat');

robotRad = 0.2;
angRange = [-120 120]*pi/180;

xyR = lidar_range2xy(lidarScan, robotRad, angRange);

pose1 = [3 -4 2*pi/3];
pose2 = [0 3 pi/2];

xyG1 = zeros(size(xyR));
xyG2 = zeros(size(xyR));

for i = 1:size(xyR,2)
    xyG1(:,i) = robot2global(pose1, xyR(:,i)');
    xyG2(:,i) = robot2global(pose2, xyR(:,i)');
end

figure; hold on; axis equal;
plot(xyG1(1,:), xyG1(2,:), '.');
plot(xyG2(1,:), xyG2(2,:), '.');
xlabel('x'); 
ylabel('y');
legend('pose1','pose2');