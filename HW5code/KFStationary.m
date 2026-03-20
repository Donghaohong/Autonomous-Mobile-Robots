function [mu, Sigma, mu0, Sigma0, muHist, SigmaHist, mapInfo] = KFStationary(mapIn, measIn, mu0, Sigma0, opts)

    if nargin < 5 || isempty(opts), opts = struct(); end
    if ~isfield(opts, 'maxRange') || isempty(opts.maxRange), opts.maxRange = 3.0; end 
    if ~isfield(opts, 'tol')      || isempty(opts.tol),      opts.tol = 1e-9; end
    if ~isfield(opts, 'R')        || isempty(opts.R),        opts.R = zeros(2); end

    if nargin < 1 || isempty(mapIn)
        map = load_map_flexible();
    else
        map = load_map_flexible(mapIn);
    end

    if nargin < 2 || isempty(measIn)
        Z = load_stationary_flexible();
    else
        Z = load_stationary_flexible(measIn);
    end

    K = size(Z, 1);

    mapInfo.map = map;

    xs = [map(:,1); map(:,3)];
    ys = [map(:,2); map(:,4)];
    mapInfo.xmin = min(xs); mapInfo.xmax = max(xs);
    mapInfo.ymin = min(ys); mapInfo.ymax = max(ys);

    [hSegs, vSegs] = split_segments_axis_aligned(map, opts.tol);
    mapInfo.hSegs = hSegs;   
    mapInfo.vSegs = vSegs;   

    sigmaNS = 0.1;   % North/South std
    sigmaEW = 0.3;   % East/West  std
    QN = sigmaNS^2;
    QE = sigmaEW^2;
    QS = sigmaNS^2;
    QW = sigmaEW^2;

    if nargin < 3 || isempty(mu0)
        mu0 = [(mapInfo.xmin + mapInfo.xmax)/2;
               (mapInfo.ymin + mapInfo.ymax)/2];
    end
    if nargin < 4 || isempty(Sigma0)
        Sigma0 = diag([25, 25]);
    end

    mu = mu0(:);
    Sigma = Sigma0(1:2,1:2);

    muHist = zeros(2, K+1);
    SigmaHist = zeros(2, 2, K+1);
    muHist(:,1) = mu;
    SigmaHist(:,:,1) = Sigma;

    A = eye(2);
    R = opts.R;

    for k = 1:K
        muBar = A * mu;
        SigmaBar = A * Sigma * A' + R;

        dN = Z(k,1); dE = Z(k,2); dS = Z(k,3); dW = Z(k,4);

        if ~isnan(dN)
            [ok, H, c] = measurement_model_from_raycast(muBar, mapInfo, 'N', opts.tol);
            if ok
                [muBar, SigmaBar] = kf_update_scalar(muBar, SigmaBar, dN, H, c, QN);
            end
        end

        if ~isnan(dE)
            [ok, H, c] = measurement_model_from_raycast(muBar, mapInfo, 'E', opts.tol);
            if ok
                [muBar, SigmaBar] = kf_update_scalar(muBar, SigmaBar, dE, H, c, QE);
            end
        end

        if ~isnan(dS)
            [ok, H, c] = measurement_model_from_raycast(muBar, mapInfo, 'S', opts.tol);
            if ok
                [muBar, SigmaBar] = kf_update_scalar(muBar, SigmaBar, dS, H, c, QS);
            end
        end

        if ~isnan(dW)
            [ok, H, c] = measurement_model_from_raycast(muBar, mapInfo, 'W', opts.tol);
            if ok
                [muBar, SigmaBar] = kf_update_scalar(muBar, SigmaBar, dW, H, c, QW);
            end
        end

        % Commit step
        mu = muBar;
        Sigma = SigmaBar;

        muHist(:,k+1) = mu;
        SigmaHist(:,:,k+1) = Sigma;
    end
end

function [mu, Sigma] = kf_update_scalar(mu, Sigma, z, H, c, Q)
    S = H * Sigma * H' + Q;      % scalar
    K = (Sigma * H') / S;        % 2x1
    innov = z - (H * mu + c);    % scalar
    mu = mu + K * innov;
    Sigma = (eye(2) - K * H) * Sigma;
end

function [ok, H, c] = measurement_model_from_raycast(mu, mapInfo, dirChar, tol)
    x = mu(1); y = mu(2);
    ok = false; H = [0 0]; c = 0;

    switch upper(dirChar)
        case 'N'
            [dist, yHit] = raycast_north(x, y, mapInfo.hSegs, tol);
            if isfinite(dist)
                ok = true; H = [0, -1]; c = yHit;   % z = yHit - y
            end

        case 'S'
            [dist, yHit] = raycast_south(x, y, mapInfo.hSegs, tol);
            if isfinite(dist)
                ok = true; H = [0, 1]; c = -yHit;  % z = y - yHit
            end

        case 'E'
            [dist, xHit] = raycast_east(x, y, mapInfo.vSegs, tol);
            if isfinite(dist)
                ok = true; H = [-1, 0]; c = xHit;  % z = xHit - x
            end

        case 'W'
            [dist, xHit] = raycast_west(x, y, mapInfo.vSegs, tol);
            if isfinite(dist)
                ok = true; H = [1, 0]; c = -xHit;  % z = x - xHit
            end

        otherwise
            error('Unknown direction %s. Use N/E/S/W.', dirChar);
    end
end

function [dist, yHit] = raycast_north(x, y, hSegs, tol)
    dist = inf; yHit = nan;
    for i = 1:size(hSegs,1)
        xMin = hSegs(i,1); xMax = hSegs(i,2); yh = hSegs(i,3);
        if x >= xMin - tol && x <= xMax + tol && yh >= y - tol
            d = yh - y;
            if d >= -tol && d < dist
                dist = d; yHit = yh;
            end
        end
    end
    if dist < 0, dist = 0; end
end

function [dist, yHit] = raycast_south(x, y, hSegs, tol)
    dist = inf; yHit = nan;
    for i = 1:size(hSegs,1)
        xMin = hSegs(i,1); xMax = hSegs(i,2); yh = hSegs(i,3);
        if x >= xMin - tol && x <= xMax + tol && yh <= y + tol
            d = y - yh;
            if d >= -tol && d < dist
                dist = d; yHit = yh;
            end
        end
    end
    if dist < 0, dist = 0; end
end

function [dist, xHit] = raycast_east(x, y, vSegs, tol)
    dist = inf; xHit = nan;
    for i = 1:size(vSegs,1)
        yMin = vSegs(i,1); yMax = vSegs(i,2); xv = vSegs(i,3);
        if y >= yMin - tol && y <= yMax + tol && xv >= x - tol
            d = xv - x;
            if d >= -tol && d < dist
                dist = d; xHit = xv;
            end
        end
    end
    if dist < 0, dist = 0; end
end

function [dist, xHit] = raycast_west(x, y, vSegs, tol)
    dist = inf; xHit = nan;
    for i = 1:size(vSegs,1)
        yMin = vSegs(i,1); yMax = vSegs(i,2); xv = vSegs(i,3);
        if y >= yMin - tol && y <= yMax + tol && xv <= x + tol
            d = x - xv;
            if d >= -tol && d < dist
                dist = d; xHit = xv;
            end
        end
    end
    if dist < 0, dist = 0; end
end

function [hSegs, vSegs] = split_segments_axis_aligned(map, tol)
    hSegs = zeros(0,3);
    vSegs = zeros(0,3);

    for i = 1:size(map,1)
        x1 = map(i,1); y1 = map(i,2);
        x2 = map(i,3); y2 = map(i,4);

        if abs(y1 - y2) <= tol
            xMin = min(x1,x2); xMax = max(x1,x2);
            hSegs(end+1,:) = [xMin, xMax, y1]; 
        elseif abs(x1 - x2) <= tol
            yMin = min(y1,y2); yMax = max(y1,y2);
            vSegs(end+1,:) = [yMin, yMax, x1]; 
        else
            warning('Non-axis-aligned segment detected (row %d). Ignored in raycast KF.', i);
        end
    end
end

function map = load_map_flexible(mapIn)
    if nargin == 0
        if isfile('HW4map.mat')
            tmp = load('HW4map.mat');
        else
            error('Cannot find HW3map.mat or HW4map.mat in current folder.');
        end
    else
        if ischar(mapIn) || isstring(mapIn)
            tmp = load(mapIn);
        else
            map = mapIn;
            return;
        end
    end

    fn = fieldnames(tmp);
    for i = 1:numel(fn)
        v = tmp.(fn{i});
        if isnumeric(v) && size(v,2) == 4
            map = double(v);
            return;
        end
    end
    error('Loaded map file, but did not find a numeric (N x 4) wall matrix.');
end

function Z = load_stationary_flexible(measIn)
    if nargin == 0
        if isfile('stationary.mat')
            tmp = load('stationary.mat');
        else
            error('Cannot find stationary.mat in current folder.');
        end
    else
        if ischar(measIn) || isstring(measIn)
            tmp = load(measIn);
        else
            Z = measIn;
            return;
        end
    end

    if isfield(tmp, 'stationary')
        Z = double(tmp.stationary);
        return;
    end

    fn = fieldnames(tmp);
    for i = 1:numel(fn)
        v = tmp.(fn{i});
        if isnumeric(v) && size(v,2) == 4
            Z = double(v);
            return;
        end
    end
    error('Loaded stationary file, but did not find variable "stationary" (K x 4).');
end