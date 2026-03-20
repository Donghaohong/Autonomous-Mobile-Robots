figure; hold on; axis equal; grid on;

% ---------- original rectangular obstacles ----------
% right-bottom rectangle
plot([1.991 1.991 3.009 3.009 1.991], [-1.990 -3.050 -3.050 -1.990 -1.990], 'k-', 'LineWidth', 1.5);

% top-middle rectangle
plot([-0.957 -0.957 1.009 1.009 -0.957], [3.990 1.990 1.990 3.990 3.990], 'k-', 'LineWidth', 1.5);

% left-bottom rectangle
plot([-1.957 -1.957 -3.991 -3.991 -1.957], [-0.990 -3.010 -3.010 -0.990 -0.990], 'k-', 'LineWidth', 1.5);

% ---------- sphere world approximation ----------
sphereWorld = [ ...
     2.500  -2.520   0.735;
     0.026   2.990   1.402;
    -2.974  -2.000   1.433
];

hSphere = gobjects(size(sphereWorld,1),1);
for i = 1:size(sphereWorld,1)
    hSphere(i) = circle([sphereWorld(i,1), sphereWorld(i,2)], sphereWorld(i,3), 300, 'r-');
    set(hSphere(i), 'LineWidth', 1.5);
end

xlabel('x');
ylabel('y');
title('Sphere World Approximation of hw5aMap');

legend([hSphere(1)], {'Sphere approximation'}, 'Location', 'bestoutside');
hold off;