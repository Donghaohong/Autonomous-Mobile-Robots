function dataStore = motionControl(Robot, maxTime)
% motionControl
%
% Deterministic simulator controller + estimation logger.
%
% ================= HOW TO SWITCH MODES =================
% Change ONLY the variable "mode" below:
%
%   mode = 'deadreck'   -> odometry integration only
%   mode = 'ekf_gps'    -> EKF with noisy GPS measurements
%   mode = 'ekf_depth'  -> EKF with depth measurements
%   mode = 'pf_depth'   -> Particle Filter with depth measurements
%
% GPS mode:
%   z = dataStore.GPS(:,2:4)          -> dimension 3x1
%   Q_gps = qGpsVar * eye(3)          -> 3x3
%
% Depth mode:
%   z = dataStore.rsdepth(:,2:end)    -> dimension Kx1
%   Q_depth should match the number of valid beams
%
% In both EKF modes:
%   state x = [x; y; theta], so
%   R = rVar * eye(3)                 -> 3x3
%
% PF mode:
%   dataStore.particles stores one full particle set per time step
%   each particle is [x y theta w]
%
% Notes:
% - Initial belief here follows Problem 3 / 5(a):
%   initialize deadReck and ekfMu using the true initial pose.
% - For PF mode, particles are initialized according to Homework 5 Part 1.
%
% Required external files:
%   integrateOdom.m
%   GjacDiffDrive.m
%   hGPS.m
%   HjacGPS.m
%   HjacDepth.m
%   EKF.m
%   PF.m
%   depthPredict.m
%   pfPredictOdom.m
%   pfWeightDepthSim.m

    if nargin < 2
        maxTime = 60;
    end

    try
        CreatePort = Robot.CreatePort;
    catch
        CreatePort = Robot;
    end

    global dataStore

    dataStore = struct( ...
        'truthPose', [], ...
        'odometry', [], ...
        'rsdepth', [], ...
        'bump', [], ...
        'beacon', [], ...
        'deadReck', [], ...
        'GPS', [], ...
        'ekfMu', [], ...
        'ekfSigma', [], ...
        'particles', [], ...
        'particlesWeighted', [] );

    noRobotCount = 0;

    % =========================================================
    % MODE SWITCH:
    %   'deadreck'
    %   'ekf_gps'
    %   'ekf_depth'
    %   'pf_depth'
    % =========================================================
    mode = 'pf_depth';

    % ---------------- Controller parameters ----------------
    vForward = 0.20;
    vReverse = -0.10;
    wTurn = 0.8;

    reverseDuration = 0.6;
    turnDuration = 1.0;

    controllerState = 'forward';
    stateStartTime = 0;
    turnDir = 1;

    % ---------------- Noise parameters ----------------
    % For 5(a):
    %   R should be 3x3
    %   Q_depth should be KxK
    %
    % For 5(b), change to:
    %   rVar = 0.001;
    %   qDepthVar = 0.01;
    %
    rVar = 0.01;
    qGpsVar = 0.001;
    qDepthVar = 0.01;

    R = rVar * eye(3);
    Q_gps = qGpsVar * eye(3);

    % ---------------- Depth measurement parameters ----------------
    % Adjust sensor_pos if your setup uses a different body-frame location.
    map = loadMapFlexible('cornerMap.mat');
    sensor_pos = [0 0.08];

    tic;
    [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);

    if isempty(dataStore.truthPose)
        error('Initial truth pose not available.');
    end

    % =========================================================
    % Initial belief (Problem 3 / 5(a)):
    % initialize deadReck and ekfMu with the true initial pose
    % =========================================================
    t0 = dataStore.truthPose(end,1);
    x0 = dataStore.truthPose(end,2:4).';

    dataStore.deadReck = [t0 x0.'];
    dataStore.ekfMu = [t0 x0.'];
    dataStore.ekfSigma = zeros(3,3,1);
    dataStore.ekfSigma(:,:,1) = diag([2 2 0.1]);

    % =========================================================
    % Initial particle set for PF (Homework 5 Part 1)
    % x in [-5,0], y in [-5,5], theta in [-0.2,0.2]
    % weights initialized uniformly
    % particles are stored as N x 4: [x y theta w]
    % =========================================================
    Npf = 500;   % use 20 for part (a-d), use 500 for part (e)
    xpf = -5 + 5*rand(Npf,1);
    ypf = -5 + 10*rand(Npf,1);
    thpf = -0.2 + 0.4*rand(Npf,1);
    wpf = ones(Npf,1) / Npf;

    particles0 = [xpf, ypf, thpf, wpf];

    % store particle history as cell arrays
    dataStore.particles = {particles0};
    dataStore.particlesWeighted = {particles0};

    while toc < maxTime

        [noRobotCount, dataStore] = readStoreSensorData(Robot, noRobotCount, dataStore);
        tNow = toc;

        % -----------------------------------------------------
        % Create noisy GPS measurement and log it into dataStore.GPS
        % (used only in ekf_gps mode, but harmless to record always)
        % -----------------------------------------------------
        if ~isempty(dataStore.truthPose)
            truth = dataStore.truthPose(end,2:4).';
            gpsNoise = chol(Q_gps,'lower') * randn(3,1);
            gpsMeas = truth + gpsNoise;
            gpsMeas(3) = wrapToPiLocal(gpsMeas(3));
            dataStore.GPS = [dataStore.GPS; tNow gpsMeas.'];
        end

        % -----------------------------------------------------
        % Dead reckoning from odometry only
        % -----------------------------------------------------
        if ~isempty(dataStore.odometry)
            d = dataStore.odometry(end,2);
            phi = dataStore.odometry(end,3);

            if isempty(dataStore.deadReck)
                if ~isempty(dataStore.truthPose)
                    initPose = dataStore.truthPose(end,2:4).';
                else
                    initPose = [0;0;0];
                end
                dataStore.deadReck = [tNow initPose.'];
            else
                prevPose = dataStore.deadReck(end,2:4).';
                poseNew = integrateOdom(prevPose, d, phi);
                poseNew(3,end) = wrapToPiLocal(poseNew(3,end));
                dataStore.deadReck = [dataStore.deadReck; tNow poseNew(:,end).'];
            end
        else
            d = 0;
            phi = 0;
        end

        % -----------------------------------------------------
        % Bump-reactive controller
        % -----------------------------------------------------
        bumpLeft = 0;
        bumpRight = 0;
        bumpFront = 0;

        if ~isempty(dataStore.bump)
            bumpRight = dataStore.bump(end,2);
            bumpLeft  = dataStore.bump(end,3);
            bumpFront = dataStore.bump(end,7);
        end

        hitWall = (bumpLeft || bumpRight || bumpFront);

        switch controllerState
            case 'forward'
                if hitWall
                    controllerState = 'reverse';
                    stateStartTime = tNow;

                    if bumpLeft && ~bumpRight
                        turnDir = -1;
                    elseif bumpRight && ~bumpLeft
                        turnDir = 1;
                    else
                        turnDir = 1;
                    end

                    vCmd = vReverse;
                    wCmd = 0;
                else
                    cycleTime = mod(tNow, 16);

                    if cycleTime < 4
                        vCmd = vForward;
                        wCmd = 0;
                    elseif cycleTime < 8
                        vCmd = vForward;
                        wCmd = 0.35;
                    elseif cycleTime < 12
                        vCmd = vForward;
                        wCmd = 0;
                    else
                        vCmd = vForward;
                        wCmd = -0.35;
                    end
                end

            case 'reverse'
                if (tNow - stateStartTime) >= reverseDuration
                    controllerState = 'turn';
                    stateStartTime = tNow;
                end
                vCmd = vReverse;
                wCmd = 0;

            case 'turn'
                if (tNow - stateStartTime) >= turnDuration
                    controllerState = 'forward';
                end
                vCmd = 0;
                wCmd = turnDir * wTurn;

            otherwise
                controllerState = 'forward';
                vCmd = 0;
                wCmd = 0;
        end

        try
            SetFwdVelAngVelCreate(CreatePort, vCmd, wCmd);
        catch
            SetFwdVelAngVelCreate(Robot, vCmd, wCmd);
        end

        % =====================================================
        % FILTER / ESTIMATION MODE SWITCH
        % =====================================================
        switch mode
            case 'deadreck'
                % No estimator update.
                % Only dataStore.deadReck is meaningful here.

            case 'ekf_gps'
                if ~isempty(dataStore.odometry) && ~isempty(dataStore.GPS)
                    ut = [d; phi];
                    z_gps = dataStore.GPS(end,2:4).';

                    mu_prev = dataStore.ekfMu(end,2:4).';
                    sigma_prev = dataStore.ekfSigma(:,:,end);

                    dynamicsFun = @(x,u) integrateOdom(x, u(1), u(2));
                    dynamicsJac = @(x,u) GjacDiffDrive(x, u);
                    measureFun = @(x) hGPS(x);
                    measureJac = @(x) HjacGPS(x);

                    [mu_next, sigma_next] = EKF( ...
                        mu_prev, ut, sigma_prev, R, z_gps, Q_gps, ...
                        dynamicsFun, dynamicsJac, measureFun, measureJac);

                    mu_next(3) = wrapToPiLocal(mu_next(3));

                    dataStore.ekfMu = [dataStore.ekfMu; tNow mu_next.'];
                    dataStore.ekfSigma(:,:,end+1) = sigma_next;
                end

            case 'ekf_depth'
                if ~isempty(dataStore.odometry) && ~isempty(dataStore.rsdepth)
                    ut = [d; phi];

                    mu_prev = dataStore.ekfMu(end,2:4).';
                    sigma_prev = dataStore.ekfSigma(:,:,end);

                    dynamicsFun = @(x,u) integrateOdom(x, u(1), u(2));
                    dynamicsJac = @(x,u) GjacDiffDrive(x, u);

                    % ---- Prediction ----
                    mu_bar = dynamicsFun(mu_prev, ut);
                    mu_bar(3) = wrapToPiLocal(mu_bar(3));

                    Gt = dynamicsJac(mu_prev, ut);
                    sigma_bar = Gt * sigma_prev * Gt' + R;

                    % ---- Current depth measurement ----
                    z_depth_full = dataStore.rsdepth(end,2:end).';
                    Kfull = length(z_depth_full);

                    zhat_full = depthPredictAuto(mu_bar, map, sensor_pos, Kfull);
                    H_full = HjacDepth(mu_bar, map, sensor_pos, Kfull);

                    valid = isfinite(z_depth_full) & ...
                            isfinite(zhat_full) & ...
                            (z_depth_full > 0) & ...
                            all(isfinite(H_full),2);

                    res = abs(z_depth_full - zhat_full);

                    mid = ceil(Kfull/2);
                    mask = false(Kfull,1);
                    mask(max(1,mid-2):min(Kfull,mid+2)) = true;

                    valid = valid & mask & (res < 0.3);

                    if any(valid)
                        z_depth = z_depth_full(valid);
                        zhat = zhat_full(valid);
                        H = H_full(valid,:);
                        Q_depth = qDepthVar * eye(length(z_depth));

                        S = H * sigma_bar * H' + Q_depth;
                        Kk = sigma_bar * H' / S;

                        innov = z_depth - zhat;
                        mu_next = mu_bar + Kk * innov;
                        mu_next(3) = wrapToPiLocal(mu_next(3));

                        sigma_next = (eye(3) - Kk * H) * sigma_bar;
                    else
                        % If no valid beams, keep prediction only
                        mu_next = mu_bar;
                        sigma_next = sigma_bar;
                    end

                    dataStore.ekfMu = [dataStore.ekfMu; tNow mu_next.'];
                    dataStore.ekfSigma(:,:,end+1) = sigma_next;
                end

            case 'pf_depth'
                if ~isempty(dataStore.odometry) && ~isempty(dataStore.rsdepth)
                    ut = [d; phi];
                    z_depth = dataStore.rsdepth(end,2:end).';

                    % previous particle set
                    particles_prev = dataStore.particles{end};

                    % dynamics function for one particle
                    predFcn = @(x,u) pfPredictOdom(x,u);

                    % predicted depth measurement for one particle
                    predMeasFcn = @(x) depthPredictAuto(x, map, sensor_pos, length(z_depth));

                    % particle weight from depth residual
                    sigmaPF = 0.2;
                    updateFcn = @(x,z) pfWeightDepthSim(x, z, predMeasFcn, sigmaPF);

                    % one PF iteration
                    [particles_next, particles_weighted] = PF( ...
                        particles_prev, ut, z_depth, predFcn, updateFcn);

                    % store the particle history
                    dataStore.particles{end+1} = particles_next;
                    dataStore.particlesWeighted{end+1} = particles_weighted;
                end

            otherwise
                error('Unknown mode. Use deadreck, ekf_gps, ekf_depth, or pf_depth.');
        end

        pause(0.05);
    end

    try
        SetFwdVelAngVelCreate(CreatePort, 0, 0);
    catch
        SetFwdVelAngVelCreate(Robot, 0, 0);
    end
end

function map = loadMapFlexible(mapIn)
    if ischar(mapIn) || isstring(mapIn)
        tmp = load(mapIn);
    elseif isstruct(mapIn)
        tmp = mapIn;
    else
        map = mapIn;
        return;
    end

    fn = fieldnames(tmp);
    for i = 1:numel(fn)
        v = tmp.(fn{i});
        if isnumeric(v) && size(v,2) == 4
            map = double(v);
            return;
        end
    end
    error('Could not find an N x 4 wall matrix in the map file.');
end

function z = depthPredictAuto(x, map, sensor_pos, K)
    angles = linspace(deg2rad(27), deg2rad(-27), K).';
    z = depthPredict(x, map, sensor_pos, angles);
    z = z(:);
end

function ang = wrapToPiLocal(ang)
    ang = atan2(sin(ang), cos(ang));
end