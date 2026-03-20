map = load('hw5Sphere.txt');
goal = [30 40];

c_att = 5;
c_rep = 1;
Q = 4;

[X,Y] = meshgrid(15:1:85, 15:1:85);
[Ugrid,Ux,Uy] = potentialPlot(map, goal, c_att, c_rep, Q, X, Y);

% clipped contour
Uplot = min(Ugrid, 5000);

figure;
contour(X, Y, Uplot, 30);
axis equal;
grid on;
hold on;
plot(goal(1), goal(2), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y');
title('Clipped Potential Field Contour');

% normalized vector field
Vx = -Ux;
Vy = -Uy;
mag = sqrt(Vx.^2 + Vy.^2) + 1e-9;

figure;
quiver(X, Y, Vx./mag, Vy./mag);
axis equal;
grid on;
hold on;
plot(goal(1), goal(2), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y');
title('Normalized Vector Field (-grad U)');