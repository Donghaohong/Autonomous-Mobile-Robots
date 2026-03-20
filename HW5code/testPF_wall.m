function testPF_wall()
% testPF_wall
% Homework 5 Particle Filter toy example

    rng(1);  % for reproducibility

    % ---------------- Problem setup ----------------
    N = 30;
    odom = [1; 0];              % d = 1, phi = 0
    z = 2 * ones(9,1);          % all 9 depth measurements are 2 m

    % initial particles
    x0 = -1 + 2*rand(N,1);      % uniform in [-1,1]
    y0 = -3 + 4*rand(N,1);      % uniform in [-3,1]
    th0 = (pi/2) * ones(N,1);   % theta = 90 deg
    w0 = (1/N) * ones(N,1);

    particles0 = [x0, y0, th0, w0];

    % function handles
    predictFcn = @(x,u) predictWallExample(x,u);
    updateFcn  = @(x,zMeas) weightWallExample(x,zMeas);

    % one PF iteration
    [particles1, particlesWeighted] = PF(particles0, odom, z, predictFcn, updateFcn);

    % ---------------- Plot ----------------
    figure;
    hold on;
    grid on;
    axis equal;

    % wall: y = 1
    xx = linspace(-2, 2, 200);
    yy = ones(size(xx));
    plot(xx, yy, 'k-', 'LineWidth', 2);

    % initial particles
    plot(particles0(:,1), particles0(:,2), 'bo', ...
        'MarkerSize', 7, 'LineWidth', 1.2);

    % final particles after one PF iteration
    plot(particles1(:,1), particles1(:,2), 'rx', ...
        'MarkerSize', 8, 'LineWidth', 1.5);

    xlabel('x');
    ylabel('y');
    title('Particle Filter: Infinite Wall Example');
    legend('Wall: y = 1', 'Initial particles', 'Final particles after 1 PF iteration', ...
        'Location', 'best');

    xlim([-2 2]);
    ylim([-3.5 2]);

    hold off;

    % optional: display weighted particles
    disp('Weighted particles before resampling:');
    disp(particlesWeighted);
end

function xPred = predictWallExample(xOld, odom)
% simple deterministic motion update

    d = odom(1);
    phi = odom(2);

    x = xOld(1);
    y = xOld(2);
    th = xOld(3);

    if abs(phi) < 1e-12
        x = x + d*cos(th);
        y = y + d*sin(th);
    else
        R = d/phi;
        x = x + R*(sin(th+phi) - sin(th));
        y = y + R*(-cos(th+phi) + cos(th));
        th = th + phi;
    end

    th = atan2(sin(th), cos(th));
    xPred = [x; y; th];
end

function w = weightWallExample(x, z)
% compute particle weight for the infinite wall y = 1
%
% Here theta = 90 deg and all beams conceptually face forward.
% The expected forward depth is distance from particle to wall:
%   zhat = 1 - y
%
% Since all 9 depth values are 2, particles with zhat near 2
% should get higher weight.

    y = x(2);

    zhat = 1 - y;     % forward distance to the wall y = 1

    if zhat <= 0
        w = 1e-12;
        return;
    end

    err = z - zhat;
    sigma = 0.25;

    w = exp(-0.5 * sum((err / sigma).^2));

    if ~isfinite(w) || w < 1e-300
        w = 1e-300;
    end
end