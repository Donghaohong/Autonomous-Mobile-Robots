function plotSphereWorld(filename)

    if nargin < 1
        filename = 'hw5Sphere.txt';
    end

    data = load(filename);

    if size(data,2) ~= 3
        error('Input file must have 3 columns: [x_center, y_center, radius].');
    end

    figure;
    hold on;
    axis equal;
    grid on;

    boundary = data(1,:);
    hBoundary = circle([boundary(1), boundary(2)], boundary(3), 400, 'k-');
    set(hBoundary, 'LineWidth', 2);

    obstacles = data(2:end,:);
    hObs = gobjects(size(obstacles,1),1);

    for i = 1:size(obstacles,1)
        xc = obstacles(i,1);
        yc = obstacles(i,2);
        rc = obstacles(i,3);

        hObs(i) = circle([xc, yc], rc, 200, 'r-');
        set(hObs(i), 'LineWidth', 1.5);
    end

    xlabel('x');
    ylabel('y');
    title('Sphere World');

    if ~isempty(hObs)
        legend([hBoundary, hObs(1)], {'Workspace boundary', 'Obstacles'}, ...
               'Location', 'bestoutside');
    else
        legend(hBoundary, 'Workspace boundary', 'Location', 'bestoutside');
    end

    hold off;
end