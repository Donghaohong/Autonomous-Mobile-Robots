function plotOccupancyGrid(dataStore, n, m, xlim, ylim)

tp = dataStore.truthPose;
b  = dataStore.bump;

N = size(tp, 1);
idx = round([N/3, 2*N/3, N]);      
idx = unique(max(1, min(N, idx))); 

for k = 1:numel(idx)
    ik = idx(k);
    Tk = tp(ik, 1);           

    tp_k = tp(1:ik, :);
    b_k  = b(b(:,1) <= Tk, :);

    L = logOddsBump(tp_k, b_k, n, m, xlim, ylim);

    P = 1 ./ (1 + exp(-L));

    figure;
    imagesc(P);            
    axis equal tight;
    set(gca, 'YDir', 'normal');
    colormap(flipud(gray));      
    colorbar;
    caxis([0 1]);

    title(sprintf('Occupancy Grid (%dx%d) @ t = %.2f s', n, m, Tk));
    xlabel('x cell index');
    ylabel('y cell index');
end

end
