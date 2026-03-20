figure;
clf;
hold on;
axis equal;
grid on;

S = load('cornerMap.mat');
fn = fieldnames(S);
map = S.(fn{1});

for i = 1:size(map,1)
    plot(map(i,[1 3]), map(i,[2 4]), 'k-', 'LineWidth', 2);
end

plot(dataStore.truthPose(:,2), dataStore.truthPose(:,3), 'g-', 'LineWidth', 2);
plot(dataStore.deadReck(:,2), dataStore.deadReck(:,3), 'r--', 'LineWidth', 2);
plot(dataStore.ekfMu(:,2), dataStore.ekfMu(:,3), 'b-', 'LineWidth', 2);

hTruth = plot(nan,nan,'g-','LineWidth',2);
hDR    = plot(nan,nan,'r--','LineWidth',2);
hEKF   = plot(nan,nan,'b-','LineWidth',2);
hEll   = plot(nan,nan,'m-','LineWidth',1.2);

ellStep = 10;
idx = 1:ellStep:size(dataStore.ekfSigma,3);
if idx(end) ~= size(dataStore.ekfSigma,3)
    idx = [idx size(dataStore.ekfSigma,3)];
end

for k = idx
    mu = dataStore.ekfMu(k,2:3).';
    P = dataStore.ekfSigma(1:2,1:2,k);
    plotCovEllipse(mu, P, 1, {'color','m','linestyle','-','linewidth',0.8}, gcf);
    hold on
end

muF = dataStore.ekfMu(end,2:3).';
PF = dataStore.ekfSigma(1:2,1:2,end);
plotCovEllipse(muF, PF, 1, {'color','m','linestyle','-','linewidth',1.8}, gcf);
hold on

xlabel('x (m)');
ylabel('y (m)');
title('Truth, Dead Reckoning, and EKF Trajectories with 1\sigma Ellipses');

xlim([min([map(:,1);map(:,3)])-0.5, max([map(:,1);map(:,3)])+0.5]);
ylim([min([map(:,2);map(:,4)])-0.5, max([map(:,2);map(:,4)])+0.5]);

legend([hTruth,hDR,hEKF,hEll], ...
       {'truthPose','deadReck','ekfMu','1\sigma EKF ellipse'}, ...
       'Location','best');

hold off;