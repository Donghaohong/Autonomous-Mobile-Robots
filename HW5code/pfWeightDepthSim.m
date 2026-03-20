function w = pfWeightDepthSim(x, z, predMeasFcn, sigma)
% pfWeightDepthSim
% Compute particle weight from depth prediction error

    zhat = predMeasFcn(x);

    valid = isfinite(z(:)) & isfinite(zhat(:)) & (z(:) > 0);

    if ~any(valid)
        w = 1e-12;
        return;
    end

    err = z(valid) - zhat(valid);

    w = exp(-0.5 * sum((err./sigma).^2));

    if ~isfinite(w) || w < 1e-300
        w = 1e-300;
    end
end