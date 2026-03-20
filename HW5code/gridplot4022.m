clc; clear; close all;

n = 40;
m = 22;

xmin = 0; xmax = 20;
ymin = 0; ymax = 11;

dx = (xmax - xmin) / n;
dy = (ymax - ymin) / m;

xCenters = xmin + (0:n-1) * dx + dx/2;   
yCenters = ymin + (0:m-1) * dy + dy/2;   

bel = gridLocalizationStationary(n, m);

figure;

plotGridBelief(xCenters, yCenters, bel);
title('Final Belief (After Measurement)');