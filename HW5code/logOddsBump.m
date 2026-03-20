function L = logOddsBump(truthPose, bump, n, m, xlim, ylim)

robotRadius = 0.16;        
sideAng = deg2rad(30);     

p0  = 0.5;                 
l0  = log(p0/(1-p0));     
pOcc = 0.90;               
lOcc = log(pOcc/(1-pOcc)); 

Lmax = 5;                

xmin = xlim(1); xmax = xlim(2);
ymin = ylim(1); ymax = ylim(2);
dx = (xmax - xmin) / n;
dy = (ymax - ymin) / m;

L = zeros(m, n);

xPose  = truthPose(:,2);
yPose  = truthPose(:,3);
thPose = truthPose(:,4);

BR = bump(:,2);
BL = bump(:,3);
BF = bump(:,7);

bumped = (BR==1) | (BL==1) | (BF==1);
eventIdx = find( bumped & ~[false; bumped(1:end-1)] ); 

numUpdated = 0;

for k = 1:numel(eventIdx)
    i = eventIdx(k);

    x = xPose(i);
    y = yPose(i);
    th = thPose(i);

    if BF(i)==1
        ang = th;
    elseif BL(i)==1
        ang = th + sideAng;
    else
        ang = th - sideAng;
    end

    cx = x + robotRadius*cos(ang);
    cy = y + robotRadius*sin(ang);

    ix = floor((cx - xmin)/dx) + 1;
    iy = floor((cy - ymin)/dy) + 1;

    if ix >= 1 && ix <= n && iy >= 1 && iy <= m
        L(iy, ix) = L(iy, ix) + (lOcc - l0);  
        numUpdated = numUpdated + 1;
    end
end

L = max(min(L, Lmax), -Lmax);

fprintf('[logOddsBump Step3] Number of successful updates within the map = %d\n', numUpdated);
fprintf('[logOddsBump Step3] nnz(L)=%d, max(L)=%.3f\n', nnz(L), max(L(:)));

end
