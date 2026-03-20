function M = binaryOccupancyFromLogOdds(dataStore, n, m, xlim, ylim)

L = logOddsBump(dataStore.truthPose, dataStore.bump, n, m, xlim, ylim);

M = (L > 0);

figure;
imagesc(M); axis equal tight;
set(gca, 'YDir', 'normal');
colormap(flipud(gray));
colorbar;
caxis([0 1]);
title(sprintf('Binary Occupancy (L>0) at final time (%dx%d)', n, m));
xlabel('x cell index');
ylabel('y cell index');

end
