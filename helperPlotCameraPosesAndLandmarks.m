function axisHandle = helperPlotCameraPosesAndLandmarks(fManager,vSet,removedFrameIds,plotCams)
% helperPlotCameraPosesAndLandmarks plots the key frame camera poses and
% triangulated 3-D point landmarks.
%
%   This is an example helper function that is subject to change or removal 
%   in future releases.

%   Copyright 2023 The MathWorks, Inc.

if nargin < 4
    % By deafult plot trajectory as a line plot. If plotCams is true the
    % function uses the plotCamera utility to draw trajectory.
    plotCams = false;
end

% Extract key frame camera poses from view set 
vId = vSet.Views.ViewId;
kfInd = true(length(vId),1);
[~,ind] = intersect(vId,removedFrameIds);
kfInd(ind) = false;
camPoses = poses(vSet,vId(kfInd));
% Extract triangulated 3-D point landmarks
xyzPoints = getXYZPoints(fManager);
% Compute indices of nearby points
indToPlot = vecnorm(xyzPoints,2,2) < 10;

axisHandle = pcshow(xyzPoints(indToPlot,:),Projection="orthographic",MarkerSize=20);
hold(axisHandle,"on")
if plotCams
    c = table(camPoses.AbsolutePose,VariableNames={'AbsolutePose'});
    plotCamera(c,Parent=axisHandle,Size=0.25);
    title(axisHandle,"Initial Structure from Motion")
else
    traj = vertcat(camPoses.AbsolutePose.Translation);
    plot3(traj(:,1),traj(:,2),traj(:,3),"r-",Parent=axisHandle);
    view(axisHandle,27.28,-2.81)
    title(axisHandle,"Estimated Trajectory and Landmarks")
end
hold off
drawnow
end