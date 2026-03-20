function [mu_next, sigma_next] = EKF(mu, ut, sigma, R, z, Q, dynamicsFun, dynamicsJac, measureFun, measureJac)
    mu_bar = dynamicsFun(mu, ut);
    G = dynamicsJac(mu, ut);
    sigma_bar = G * sigma * G' + R;

    z_hat = measureFun(mu_bar);
    H = measureJac(mu_bar);

    S = H * sigma_bar * H' + Q;
    K = sigma_bar * H' / S;

    mu_next = mu_bar + K * (z - z_hat);
    mu_next(3) = atan2(sin(mu_next(3)), cos(mu_next(3)));

    sigma_next = (eye(size(sigma_bar)) - K * H) * sigma_bar;
end