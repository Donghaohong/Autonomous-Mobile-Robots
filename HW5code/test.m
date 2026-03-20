m = load('HW4map.mat'); map = m.HW4map;
s = load('stationary.mat'); Z = s.stationary;

% Case A
mu0A = [10; 5.5];  Sigma0A = diag([25 25]);
[muA, SigA] = KFStationary(map, Z, mu0A, Sigma0A);
plotStationaryKFResult(map, mu0A, Sigma0A, muA, SigA);

% Case B
mu0B = [1; 10];    Sigma0B = diag([4 4]);
[muB, SigB] = KFStationary(map, Z, mu0B, Sigma0B);
plotStationaryKFResult(map, mu0B, Sigma0B, muB, SigB);

% Case C
mu0C = [15; 2];    Sigma0C = diag([0.01 0.01]);
[muC, SigC] = KFStationary(map, Z, mu0C, Sigma0C);
plotStationaryKFResult(map, mu0C, Sigma0C, muC, SigC);