load('HW2map.mat');   

n = 10;
m = 10;

xmin = 0; xmax = 20;
ymin = 0; ymax = 11;

dx = (xmax - xmin) / n;
dy = (ymax - ymin) / m;

xCenters = xmin + (0:n-1) * dx + dx/2;   
yCenters = ymin + (0:m-1) * dy + dy/2;   

bel0 = ones(n, m) / (n * m);

bel = gridLocalizationStationary(n, m);

figure;

subplot(1,2,1)
plotGridBelief(xCenters, yCenters, bel0');
title('Initial Belief (Uniform Prior)');
hold on;

for k = 1:size(HW3map,1)
    x1 = HW3map(k,1); y1 = HW3map(k,2);
    x2 = HW3map(k,3); y2 = HW3map(k,4);
    plot([x1 x2], [y1 y2], 'r-', 'LineWidth', 2);
end
xlim([xmin xmax]); ylim([ymin ymax]);
hold off;

subplot(1,2,2)
plotGridBelief(xCenters, yCenters, bel');
title('Final Belief (After Measurement)');
hold on;

for k = 1:size(HW3map,1)
    x1 = HW3map(k,1); y1 = HW3map(k,2);
    x2 = HW3map(k,3); y2 = HW3map(k,4);
    plot([x1 x2], [y1 y2], 'r-', 'LineWidth', 2);
end
xlim([xmin xmax]); ylim([ymin ymax]);
hold off;
