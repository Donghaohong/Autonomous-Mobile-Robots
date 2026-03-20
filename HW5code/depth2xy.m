function [xyR, rCorr, angles] = depth2xy(depthR, camOffset, angRange)

depthR = depthR(:)';  

depthR = depthR(2:end);

N = numel(depthR);
angles = linspace(angRange(1), angRange(2), N);

valid = depthR > 0;         
r = depthR;
r(~valid) = NaN;

d_meas = [0.6000, 1.1813, 1.7386, 2.4433, 2.9895];   
d_true = [0.6096, 1.2192, 1.8288, 2.4384, 3.0480];  

rCorr = nan(1, N);
if any(valid)
    r_clamped = min(max(r(valid), min(d_meas)), max(d_meas));

    rCorr(valid) = interp1(d_meas, d_true, r_clamped, 'linear');
end

xC = rCorr .* cos(angles);
yC = rCorr .* sin(angles);

xR = xC + camOffset(1);
yR = yC + camOffset(2);

xyR = [xR; yR];

xyR(:, ~valid) = NaN;

end
