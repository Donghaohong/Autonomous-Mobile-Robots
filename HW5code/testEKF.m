function [mu_next_gps, sigma_next_gps, mu_next_depth, sigma_next_depth] = ...
    testEKF(mu, ut, sigma, R, z_gps, Q_GPS, z_depth, Q_depth, map, sensor_pos, n_rs_rays)
% testEKF: Performs one step of the extended Kalman Filter, outputs the belief given previous belief
%
%   INPUTS
%       mu           previous vector of pose state (mu(t-1)
%       ut           current command [d; phi]
%       sigma        previous covariance matrix
%       R            state model noise covariance matrix
%       z_gps        current gps measurement vector
%       Q_GPS        GPS measurement noise covariance matrix
%       z_depth      depth measurement vector
%       Q_depth      Realsense depth measurement noise covariance matrix
%       map          map of the environment
%       sensor_pos   sensor position in the robot frame [x y]
%       n_rs_rays    number of evenly distributed realsense depth rays
%       (27...-27) degrees
%
%   OUTPUTS
%       mu_next_gps      current estimate of vector of pose state (gps)
%       sigma_next_gps   current covariance matrix (gps)
%       mu_next_depth    current estimate of vector of pose state (depth)
%       sigma_next_depth current covariance matrix (depth)
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 4
%   First, Last Name

    % you can create pointers to functions in this way:   
    % dynamicsJac   = @(x,u) GjacDiffDrive(x, u); %pointer to jacobian of the dynamics
    % you can create a pointer and send extra parameters in this way:
    % measureJac   = @(x) HjacDepth(x, map, sensor_pos, n_rs_rays); 
    % then, inside your filter, you can call it like this:
    % z = measureJac(mu_prev);

    dynamicsFun = @(x,u) integrateOdom(x, u(1), u(2));
    dynamicsJac = @(x,u) GjacDiffDrive(x, u);

    measureGPS = @(x) hGPS(x);
    measureJacGPS = @(x) HjacGPS(x);

    measureDepth = @(x) depthPredict(x, map, sensor_pos, n_rs_rays);
    measureJacDepth = @(x) HjacDepth(x, map, sensor_pos, n_rs_rays);
    
    % estimate the state with GPS data using EKF
    [mu_next_gps, sigma_next_gps] = EKF( ...
        mu, ut, sigma, R, z_gps, Q_GPS, ...
        dynamicsFun, dynamicsJac, measureGPS, measureJacGPS);
    
    % estimate the state with depth data using EKF
    [mu_next_depth, sigma_next_depth] = EKF( ...
        mu, ut, sigma, R, z_depth, Q_depth, ...
        dynamicsFun, dynamicsJac, measureDepth, measureJacDepth);

end

function z = depthPredict(x, map, sensor_pos, K)
    x = x(:);
    sensor_pos = sensor_pos(:);

    px = x(1);
    py = x(2);
    th = x(3);

    c = cos(th);
    s = sin(th);

    ox = px + c * sensor_pos(1) - s * sensor_pos(2);
    oy = py + s * sensor_pos(1) + c * sensor_pos(2);

    alphas = linspace(deg2rad(27), deg2rad(-27), K);
    z = nan(K,1);

    for i = 1:K
        a = alphas(i);
        ang = th + a;
        dx = cos(ang);
        dy = sin(ang);

        bestT = inf;

        for kk = 1:size(map,1)
            x1 = map(kk,1);
            y1 = map(kk,2);
            x2 = map(kk,3);
            y2 = map(kk,4);

            vx = x2 - x1;
            vy = y2 - y1;

            den = dx * vy - dy * vx;
            if abs(den) < 1e-12
                continue;
            end

            wx = x1 - ox;
            wy = y1 - oy;

            t = (wx * vy - wy * vx) / den;
            u = (wx * dy - wy * dx) / den;

            if (t >= 0) && (u >= 0) && (u <= 1)
                if t < bestT
                    bestT = t;
                end
            end
        end

        if isfinite(bestT)
            z(i) = bestT * cos(a);
        else
            z(i) = NaN;
        end
    end
end