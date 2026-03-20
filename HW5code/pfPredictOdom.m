function xNew = pfPredictOdom(xOld, u)
% pfPredictOdom
% Motion prediction for one particle using odometry

    poseNew = integrateOdom(xOld, u(1), u(2));
    xNew = poseNew(:,end);
    xNew(3) = atan2(sin(xNew(3)), cos(xNew(3)));
end