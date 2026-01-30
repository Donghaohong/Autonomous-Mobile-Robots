function[depth] = depthPredict(robotPose,map,sensorOrigin,angles)
% DEPTHPREDICT: predict the depth measurements for a robot given its pose
% and the map
%
%   DEPTH = DEPTHPREDICT(ROBOTPOSE,MAP,SENSORORIGIN,ANGLES) returns
%   the expected depth measurements for a robot 
%
%   INPUTS
%       robotPose   	3-by-1 pose vector in global coordinates (x,y,theta)
%       map         	N-by-4 matrix containing the coordinates of walls in
%                   	the environment: [x1, y1, x2, y2]
%       sensorOrigin	origin of the sensor-fixed frame in the robot frame: [x y]
%       angles      	K-by-1 vector of the angular orientation of the range
%                   	sensor(s) in the sensor-fixed frame, where 0 points
%                   	forward. All sensors are located at the origin of
%                   	the sensor-fixed frame.
%
%   OUTPUTS
%       depth       	K-by-1 vector of depths (meters)
%
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 2
K = length(angles);
depth = inf(K,1);

robotPose = robotPose(:);
angles    = angles(:);

robotX     = robotPose(1);
robotY     = robotPose(2);
robotTheta = robotPose(3);

c = cos(robotTheta);
s = sin(robotTheta);

sensorX_robot = sensorOrigin(1);
sensorY_robot = sensorOrigin(2);

sensorPosGlobal = [ ...
    robotX + c*sensorX_robot - s*sensorY_robot, ...
    robotY + s*sensorX_robot + c*sensorY_robot ];

numWalls = size(map, 1);

EPS = 1e-12;

for k = 1:K

    rayAngleGlobal = robotTheta + angles(k);

    rayDirX = cos(rayAngleGlobal);
    rayDirY = sin(rayAngleGlobal);

    xdepth_all = [];

    for i = 1:numWalls
        wallX1 = map(i,1);
        wallY1 = map(i,2);
        wallX2 = map(i,3);
        wallY2 = map(i,4);

        wallDirX = wallX2 - wallX1;
        wallDirY = wallY2 - wallY1;

        originToWallX = wallX1 - sensorPosGlobal(1);
        originToWallY = wallY1 - sensorPosGlobal(2);

        crossRayWall = rayDirX * wallDirY - rayDirY * wallDirX;

        if abs(crossRayWall) < EPS
            continue; 
        end

        rayParam = (originToWallX * wallDirY - originToWallY * wallDirX) / crossRayWall;
        segParam = (originToWallX * rayDirY  - originToWallY * rayDirX ) / crossRayWall;

        if rayParam < 0 || segParam < 0 || segParam > 1
            continue;
        end

        intersectX = sensorPosGlobal(1) + rayParam * rayDirX;
        intersectY = sensorPosGlobal(2) + rayParam * rayDirY;

        dx = intersectX - robotX;
        dy = intersectY - robotY;

        pointRobotX =  c*dx + s*dy;

        pointSensorX = pointRobotX - sensorX_robot;

        xdepth = pointSensorX; 

        if xdepth > 0
            xdepth_all(end+1,1) = xdepth;
        end
    end

    if ~isempty(xdepth_all)
        depth(k) = min(xdepth_all);
    else
        depth(k) = inf;
    end
end
end
