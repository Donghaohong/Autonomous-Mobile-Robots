function figHandle = plotStationaryKFResult(map, mu0, Sigma0, muF, SigmaF)
%plotStationaryKFResult  Plot map + initial/final mean and 1-sigma covariance ellipses.
%
% Call patterns supported:
%   plotStationaryKFResult()  
%       -> auto-runs KFStationary() and uses mapInfo.map to plot.
%
%   plotStationaryKFResult(map, mu0, Sigma0, muF, SigmaF)
%       -> explicit plotting using provided values.
%
% Requires:
%   plotCovEllipse.m in MATLAB path.

    % -----------------------------
    % 0) Optional-arg behavior
    % -----------------------------
    if nargin == 0
        % Auto-run KF + use map from KFStationary output
        [muF, SigmaF, mu0, Sigma0, ~, ~, mapInfo] = KFStationary();
        map = mapInfo.map;
    elseif nargin ~= 5
        error('Usage: plotStationaryKFResult() OR plotStationaryKFResult(map, mu0, Sigma0, muF, SigmaF).');
    end

    % If user passed "map = load('HW4map.mat')" (a struct), extract the Nx4 matrix
    if isstruct(map)
        f = fieldnames(map);
        found = false;
        for i = 1:numel(f)
            v = map.(f{i});
            if isnumeric(v) && size(v,2) == 4
                map = v;
                found = true;
                break;
            end
        end
        if ~found
            error('map struct does not contain an (N x 4) numeric wall matrix.');
        end
    end

    % ---- safety: only use x,y ----
    mu0 = mu0(:);  muF = muF(:);
    mu0 = mu0(1:2); muF = muF(1:2);
    Sigma0 = Sigma0(1:2, 1:2);
    SigmaF = SigmaF(1:2, 1:2);

    % ---- map bounds for nice axis limits ----
    xs = [map(:,1); map(:,3)];
    ys = [map(:,2); map(:,4)];
    pad = 0.5;

    figHandle = figure; clf;
    hold on; axis equal; grid on;

    % ---- plot walls ----
    for i = 1:size(map,1)
        plot(map(i,[1 3]), map(i,[2 4]), 'k-', 'LineWidth', 2, 'HandleVisibility','off');
    end

    % ---- plot means ----
    hMu0 = plot(mu0(1), mu0(2), 'ro', 'MarkerFaceColor','r', 'MarkerSize', 7);
    hMuF = plot(muF(1), muF(2), 'bo', 'MarkerFaceColor','b', 'MarkerSize', 7);

    % ---- plot 1-sigma ellipses ----
    hE0 = plotCovEllipse(mu0, Sigma0, 1, {'color','r','linestyle','--','linewidth',1.8}, figHandle);
    hEF = plotCovEllipse(muF, SigmaF, 1, {'color','b','linestyle','-','linewidth',1.8}, figHandle);

    set(hMu0, 'DisplayName', '\mu_0 (initial mean)');
    set(hMuF, 'DisplayName', '\mu_f (final mean)');
    set(hE0,  'DisplayName', '1\sigma initial ellipse');
    set(hEF,  'DisplayName', '1\sigma final ellipse');

    xlabel('x (m)');
    ylabel('y (m)');
    title('Stationary KF: Initial/Final Mean + 1\sigma Covariance Ellipses');

    xlim([min(xs)-pad, max(xs)+pad]);
    ylim([min(ys)-pad, max(ys)+pad]);

    legend('Location','best');
    hold off;
end