function H = HjacDepth(x, map, sensor_pos, K)
% HjacDepth: output the jacobian of the depth measurement. Returns the H matrix
%
%   INPUTS
%       x            3-by-1 vector of pose
%       map          of environment, n x [x1 y1 x2 y2] walls
%       sensor_pos   sensor position in the body frame [1x2]
%       K            number of measurements (rays) the sensor gets between 27 to -27 
%
%   OUTPUTS
%       H            Kx3 jacobian matrix
%
%   Cornell University
%   Autonomous Mobile Robots
%   Homework 4
%   Last, First Name
    x = x(:);
    sensor_pos = sensor_pos(:);
    if numel(x) ~= 3, error('x must be 3x1 [x;y;theta].'); end
    if numel(sensor_pos) ~= 2, error('sensor_pos must be 1x2 or 2x1.'); end
    if size(map,2) ~= 4, error('map must be n x 4 [x1 y1 x2 y2].'); end

    alphas = linspace(deg2rad(27), deg2rad(-27), K);

    eps_xy = 1e-4;   % m
    eps_th = 1e-4;   % rad

    function_z = @(xx) 0; %#ok<NASGU>  

    % baseline z0
    z0 = nan(K,1);
    px = x(1); py = x(2); th = x(3);
    c = cos(th); s = sin(th);
    ox = px + c*sensor_pos(1) - s*sensor_pos(2);
    oy = py + s*sensor_pos(1) + c*sensor_pos(2);

    for i = 1:K
        a = alphas(i);
        ang = th + a;
        dx = cos(ang); dy = sin(ang);      
        bestT = inf;

        for kk = 1:size(map,1)
            x1 = map(kk,1); y1 = map(kk,2);
            x2 = map(kk,3); y2 = map(kk,4);

            vx = x2 - x1; vy = y2 - y1;
            den = dx*vy - dy*vx;          
            if abs(den) < 1e-12
                continue;
            end

            wx = x1 - ox;
            wy = y1 - oy;

            t = (wx*vy - wy*vx) / den;       
            u = (wx*dy - wy*dx) / den;       

            if (t >= 0) && (u >= 0) && (u <= 1)
                if t < bestT
                    bestT = t;
                end
            end
        end

        if isfinite(bestT)
            z0(i) = bestT * cos(a);
        else
            z0(i) = NaN;
        end
    end

    H = zeros(K,3);

    for j = 1:3
        epsj = eps_xy;
        if j == 3, epsj = eps_th; end

        xp = x; xp(j) = xp(j) + epsj;
        xm = x; xm(j) = xm(j) - epsj;

        zp = nan(K,1);
        px = xp(1); py = xp(2); th = xp(3);
        c = cos(th); s = sin(th);
        ox = px + c*sensor_pos(1) - s*sensor_pos(2);
        oy = py + s*sensor_pos(1) + c*sensor_pos(2);

        for i = 1:K
            a = alphas(i);
            ang = th + a;
            dx = cos(ang); dy = sin(ang);
            bestT = inf;

            for kk = 1:size(map,1)
                x1 = map(kk,1); y1 = map(kk,2);
                x2 = map(kk,3); y2 = map(kk,4);

                vx = x2 - x1; vy = y2 - y1;
                den = dx*vy - dy*vx;
                if abs(den) < 1e-12
                    continue;
                end

                wx = x1 - ox;
                wy = y1 - oy;

                t = (wx*vy - wy*vx) / den;
                u = (wx*dy - wy*dx) / den;

                if (t >= 0) && (u >= 0) && (u <= 1)
                    if t < bestT
                        bestT = t;
                    end
                end
            end

            if isfinite(bestT)
                zp(i) = bestT * cos(a);
            else
                zp(i) = NaN;
            end
        end

        zm = nan(K,1);
        px = xm(1); py = xm(2); th = xm(3);
        c = cos(th); s = sin(th);
        ox = px + c*sensor_pos(1) - s*sensor_pos(2);
        oy = py + s*sensor_pos(1) + c*sensor_pos(2);

        for i = 1:K
            a = alphas(i);
            ang = th + a;
            dx = cos(ang); dy = sin(ang);
            bestT = inf;

            for kk = 1:size(map,1)
                x1 = map(kk,1); y1 = map(kk,2);
                x2 = map(kk,3); y2 = map(kk,4);

                vx = x2 - x1; vy = y2 - y1;
                den = dx*vy - dy*vx;
                if abs(den) < 1e-12
                    continue;
                end

                wx = x1 - ox;
                wy = y1 - oy;

                t = (wx*vy - wy*vx) / den;
                u = (wx*dy - wy*dx) / den;

                if (t >= 0) && (u >= 0) && (u <= 1)
                    if t < bestT
                        bestT = t;
                    end
                end
            end

            if isfinite(bestT)
                zm(i) = bestT * cos(a);
            else
                zm(i) = NaN;
            end
        end

        for i = 1:K
            if isfinite(zp(i)) && isfinite(zm(i))
                H(i,j) = (zp(i) - zm(i)) / (2*epsj);
            else
                H(i,j) = 0;
            end
        end
    end
end
    