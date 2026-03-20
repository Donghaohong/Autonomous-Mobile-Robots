function bel = gridLocalizationStationary(n, m)

load('HW2map.mat');      
load('stationary.mat');

%disp(size(HW3map));
%disp(size(stationary));

z = mean(stationary, 1, 'omitnan');
%disp(z);

xmin = 0; xmax = 20;
ymin = 0; ymax = 11;

dx = (xmax - xmin) / n;
dy = (ymax - ymin) / m;

bel = zeros(n, m);

maxRange = 3.0;
sig = [0.1, 0.3, 0.1, 0.3];

for ix = 1:n
    for iy = 1:m
        x0 = xmin + (ix - 0.5) * dx;
        y0 = ymin + (iy - 0.5) * dy;

        dN = NaN; dE = NaN; dS = NaN; dW = NaN;
        bestN = inf; bestE = inf; bestS = inf; bestW = inf;

        for k = 1:size(HW3map,1)
            x1 = HW3map(k,1); y1 = HW3map(k,2);
            x2 = HW3map(k,3); y2 = HW3map(k,4);

            if x1 == x2
                xv = x1;
                ylow = min(y1,y2);
                yhigh = max(y1,y2);

                if (y0 >= ylow) && (y0 <= yhigh) && (x0 < xv)
                    d = xv - x0;
                    if d < bestE
                        bestE = d; dE = d;
                    end
                end

                if (y0 >= ylow) && (y0 <= yhigh) && (x0 > xv)
                    d = x0 - xv;
                    if d < bestW
                        bestW = d; dW = d;
                    end
                end
            
            elseif y1 == y2
                yh = y1;
                xlow  = min(x1,x2);
                xhigh = max(x1,x2);

                if (x0 >= xlow) && (x0 <= xhigh) && (y0 < yh)
                    d = yh - y0;
                    if d < bestN
                        bestN = d; dN = d;
                    end
                end

                if (x0 >= xlow) && (x0 <= xhigh) && (y0 > yh)
                    d = y0 - yh;
                    if d < bestS
                        bestS = d; dS = d;
                    end
                end
            end
        end

        if ~isnan(dN) && dN > maxRange, dN = NaN; end
        if ~isnan(dE) && dE > maxRange, dE = NaN; end
        if ~isnan(dS) && dS > maxRange, dS = NaN; end
        if ~isnan(dW) && dW > maxRange, dW = NaN; end

        d = [dN dE dS dW];

        p = 1.0;

        %for dir = 1:4
        %    if ~isnan(z(dir)) && ~isnan(d(dir))
        %        p = p * (1/(sqrt(2*pi)*sig(dir))) * exp(-0.5*((d(dir)-z(dir))/sig(dir))^2);
        %    end
        %end

        for dir = 1:4
            zi = z(dir);
            di = d(dir);
        
            if isnan(zi)
                if isnan(di)
                else
                    p = p * 1e-12;
                end
            else
                if isnan(di)
                    p = p * 1e-12;
                else
                    p = p * (1/(sqrt(2*pi)*sig(dir))) * exp(-0.5*((di-zi)/sig(dir))^2);
                end
            end
        end


        bel(ix, iy) = p;
    end
end

s = sum(bel(:));
if s > 0
    bel = bel / s;
end

end