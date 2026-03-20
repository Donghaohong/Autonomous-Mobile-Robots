function [particlesNew, particlesWeighted] = PF(particles, odom, z, predictFcn, updateFcn)
% PF
% One iteration of a generic particle filter
%
% Inputs:
%   particles    N x 4 matrix, each row = [x y theta w]
%   odom         2 x 1 input [d; phi]
%   z            K x 1 measurement vector
%   predictFcn   function handle for motion prediction
%   updateFcn    function handle for particle weighting
%
% Outputs:
%   particlesNew      N x 4 resampled particle set
%   particlesWeighted N x 4 weighted particle set before resampling

    N = size(particles, 1);

    % ---------------- Prediction ----------------
    particlesPred = zeros(N,4);
    for i = 1:N
        xOld = particles(i,1:3).';
        xPred = predictFcn(xOld, odom);
        xPred(3) = atan2(sin(xPred(3)), cos(xPred(3)));
        particlesPred(i,1:3) = xPred.';
    end

    % ---------------- Weight update ----------------
    w = zeros(N,1);
    for i = 1:N
        xPred = particlesPred(i,1:3).';
        w(i) = updateFcn(xPred, z);
    end

    % normalize weights
    if ~all(isfinite(w)) || sum(w) <= 0
        w = ones(N,1) / N;
    else
        w = w / sum(w);
    end

    particlesWeighted = [particlesPred(:,1:3), w];

    % ---------------- Resampling ----------------
    idx = systematicResample(w);
    particlesResampled = particlesPred(idx,1:3);

    particlesNew = [particlesResampled, (1/N)*ones(N,1)];
end

function idx = systematicResample(w)
    N = length(w);
    edges = cumsum(w);
    edges(end) = 1;

    r = rand / N;
    positions = r + (0:N-1)'/N;

    idx = zeros(N,1);
    i = 1;
    j = 1;

    while i <= N
        if positions(i) < edges(j)
            idx(i) = j;
            i = i + 1;
        else
            j = j + 1;
        end
    end
end