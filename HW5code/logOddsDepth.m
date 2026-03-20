function L = logOddsDepth(truthPose, rsdepth, n, m, xlim, ylim)

Np = size(truthPose,1);
Nd = size(rsdepth,1);
K  = size(rsdepth,2) - 1;

tPose  = truthPose(:,1);
tDepth = rsdepth(:,1);

fprintf('[logOddsDepth] Np=%d, Nd=%d, K=%d beams/frame\n', Np, Nd, K);

xmin = xlim(1); xmax = xlim(2);
ymin = ylim(1); ymax = ylim(2);
dx = (xmax - xmin) / n;
dy = (ymax - ymin) / m;

p0    = 0.5;              
l0    = log(p0/(1-p0));     
pOcc  = 0.90;             
pFree = 0.30;            
lOcc  = log(pOcc/(1-pOcc));  
lFree = log(pFree/(1-pFree));

Lmax = 5;               

minRange = 0.05;
maxRange = 2.00;

FOV = deg2rad(60);

occThickness = 0.10;      

step = 0.5 * min(dx, dy);

sensOffset = [0; 0.08];

idxSnap = round([Np/3, 2*Np/3, Np]);
idxSnap = unique(max(1, min(Np, idxSnap)));

idxDepth = interp1(tDepth, 1:Nd, tPose, 'nearest', 'extrap');
idxDepth = max(1, min(Nd, round(idxDepth)));

dtAlign = abs(tDepth(idxDepth) - tPose);
fprintf('[logOddsDepth] alignment mean=%.4f s, max=%.4f s\n', mean(dtAlign), max(dtAlign));

L = zeros(m, n);

snapPtr  = 1;
nextSnap = idxSnap(snapPtr);

numFreeUpdates = 0;
numOccUpdates  = 0;

for ip = 1:Np
    id = idxDepth(ip);

    x  = truthPose(ip,2);
    y  = truthPose(ip,3);
    th = truthPose(ip,4);

    xs = x + sensOffset(1)*cos(th) - sensOffset(2)*sin(th);
    ys = y + sensOffset(1)*sin(th) + sensOffset(2)*cos(th);

    d = rsdepth(id, 2:end);   

    beamRel = linspace(-FOV/2, FOV/2, K);
    beamAng = th + beamRel;

    valid = isfinite(d) & (d > minRange) & (d < maxRange);

    for j = 1:K
        if ~valid(j)
            continue;
        end

        rEnd = d(j);
        ang  = beamAng(j);

        rFreeMax = max(0, rEnd - occThickness);
        rr = step:step:rFreeMax;
        for r = rr
            wx = xs + r*cos(ang);
            wy = ys + r*sin(ang);

            ix = floor((wx - xmin)/dx) + 1;
            iy = floor((wy - ymin)/dy) + 1;

            if ix>=1 && ix<=n && iy>=1 && iy<=m
                L(iy, ix) = L(iy, ix) + (lFree - l0);
                numFreeUpdates = numFreeUpdates + 1;
            end
        end

        rr2 = max(step, rEnd - occThickness):step:rEnd;
        for r = rr2
            wx = xs + r*cos(ang);
            wy = ys + r*sin(ang);

            ix = floor((wx - xmin)/dx) + 1;
            iy = floor((wy - ymin)/dy) + 1;

            if ix>=1 && ix<=n && iy>=1 && iy<=m
                L(iy, ix) = L(iy, ix) + (lOcc - l0);
                numOccUpdates = numOccUpdates + 1;
            end
        end
    end

    % L = max(min(L, Lmax), -Lmax);
    % 
    % if ip == nextSnap
    %     tp = truthPose(ip,1);
    %     P = 1 ./ (1 + exp(-L));  
    % 
    %     figure;
    %     imagesc(P);  axis equal tight;
    %     set(gca,'YDir','normal');
    %     colormap(flipud(gray)); colorbar;
    %     caxis([0 1]);
    %     title(sprintf('Depth Occupancy (%dx%d) @ t=%.2f s', n, m, tp));
    %     xlabel('x cell index'); ylabel('y cell index');
    % 
    %     fprintf('[logOddsDepth] snapshot ip=%d, t=%.2f: nnz(L)=%d, min=%.3f, max=%.3f\n', ...
    %         ip, tp, nnz(L), min(L(:)), max(L(:)));
    % 
    %     snapPtr = snapPtr + 1;
    %     if snapPtr <= numel(idxSnap)
    %         nextSnap = idxSnap(snapPtr);
    %     else
    %         nextSnap = inf;
    %     end
    % end
end

% fprintf('[logOddsDepth] total free updates=%d, occ updates=%d\n', numFreeUpdates, numOccUpdates);
% fprintf('[logOddsDepth] final nnz(L)=%d, min(L)=%.3f, max(L)=%.3f\n', nnz(L), min(L(:)), max(L(:)));

end

