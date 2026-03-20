function [lFinalBump,lFinalDepth]=TestOccupancyGrid(dataStore,l_0,NumCellsX,NumCellsY,boundaryX,boundaryY)
% TESTOCCUPANCYGRID 
% Test function for MAE 4180/5180 CS 3758, Homework 5. 
% Returns and plots the final occupancy grids using the bump and depth sensors.
% Will create two (2) figures containing the occupancy grids.
%
%       TestOccupancyGrid(dataStore,l_0,NumCellsX,NumCellsY,boundaryX,boundaryY)
%
%       INPUTS:
%           dataStore   struct from running SimulatorGUI
%           l_0         initial log odds (scalar value)
%           NumCellsX   number of cells in the x direction (integer)
%           NumCellsY   number of cells in the y direction (integer)
%           boundaryX   boundary of the environment in the x direction.
%                       1 x 2 array [min_x max_x]
%           boundaryY   boundary of the environment in the Y direction.
%                       1 x 2 array [min_y max_y]
%       OUTPUTS:
%           lFinalBump  Final occupancy grid using bump sensor
%           lFinalDepth Final occupancy grid using depth sensor
%       Figures Created:
%           Figure 1    Occupancy grid using bump sensor
%           Figure 2    Occupancy grid from depth information

% Cornell University
% Autonomous Mobile Robots
% Homework #5
% Hong, Donghao
truthPose = dataStore.truthPose;
bump      = dataStore.bump;
rsdepth   = dataStore.rsdepth;

lFinalBump  = logOddsBump(truthPose, bump,   NumCellsX, NumCellsY, boundaryX, boundaryY);
lFinalDepth = logOddsDepth(truthPose, rsdepth,NumCellsX, NumCellsY, boundaryX, boundaryY);

if abs(l_0) > 1e-12
    lFinalBump  = lFinalBump  + l_0;
    lFinalDepth = lFinalDepth + l_0;
end

tFinal = truthPose(end,1);

pBump = 1 ./ (1 + exp(-lFinalBump));

figure(1); clf;
imagesc(pBump'); axis equal tight;
set(gca,'YDir','normal');
colormap(flipud(gray)); colorbar;
caxis([0 1]);
title(sprintf('Bump Occupancy (%dx%d) @ final time t=%.2f s', NumCellsX, NumCellsY, tFinal));
xlabel('x cell index'); ylabel('y cell index');

pDepth = 1 ./ (1 + exp(-lFinalDepth));

figure(2); clf;
imagesc(pDepth'); axis equal tight;
set(gca,'YDir','normal');
colormap(flipud(gray)); colorbar;
caxis([0 1]);
title(sprintf('Depth Occupancy (%dx%d) @ final time t=%.2f s', NumCellsX, NumCellsY, tFinal));
xlabel('x cell index'); ylabel('y cell index');

end