map = load('hw5Sphere.txt');
goal = [30 40];
c_att = 5;
c_rep = 1;
Q = 4;

[X,Y] = meshgrid(15:1:85, 15:1:85);
points = [X(:), Y(:)];

TestSphereWorldPot(map, goal, c_att, c_rep, Q, points);