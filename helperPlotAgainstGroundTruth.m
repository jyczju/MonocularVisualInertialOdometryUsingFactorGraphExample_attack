function helperPlotAgainstGroundTruth(vSet,groundTruth,cameraToIMUTransform,frameIds,axisHandle,nonKeyframeViewIds,scaleUsingGroundTruth)
%helperPlotAgainstGroundTruth helper function to plot the estimated and
%   ground truth key frame poses on the same axis for comparison. 
%
%
%   This is an example helper function that is subject to change or removal 
%   in future releases.

%   Copyright 2022 The MathWorks, Inc.

if nargin < 7
    % by default plot the estimated poses as is. don't scale them using ground truth. 
    scaleUsingGroundTruth = false;
end

% extract the key-frame view ids
numCam = min(vSet.NumViews,length(frameIds));
vIds = vSet.Views.ViewId(1:numCam);
[~,vR] = intersect(vIds,nonKeyframeViewIds);
ff = true(size(vIds));
ff(vR) = false;
vIds = vIds(ff);
keyFrameViewIds = frameIds(ff);
numCam = length(vIds);

% extract ground truth key frame poses and convert them to first key frame
% reference coordinate frame
gPo = groundTruth(keyFrameViewIds,:);
g1 = se3(quat2rotm(gPo(:,4:7)),gPo(:,1:3));
g2 = g1(1).inv()*g1;
trajGroundTruth = cat(1,g2.trvec);

% extract key frame poses from viewset and convert them to IMU reference
% frame with the help of Camera to IMU transform
cPo = poses(vSet,vIds);
ppo1 = se3(cat(3,cPo.AbsolutePose.R),cat(1,cPo.AbsolutePose.Translation))*(cameraToIMUTransform.inv());
ppo2 = (ppo1(1).inv)*ppo1;
cameraPoses = cat(1,ppo2.trvec);

if scaleUsingGroundTruth
    % scale the camera poses to groud truth scale for proper comparison
    scaleComputedUsingGTruth = median(vecnorm(trajGroundTruth(:,1:3).'))/median(vecnorm(cameraPoses(:,1:3).'));
    trajEstScaled = scaleComputedUsingGTruth*cameraPoses(:,1:3);
else
    trajEstScaled = cameraPoses(:,1:3);
end

% plot the estimated poses and ground truth on the same axes specified by
% axisHandle
plot3(trajGroundTruth(:,1),trajGroundTruth(:,2),trajGroundTruth(:,3),'g.-','Parent',axisHandle,'LineWidth',1,'MarkerSize',1);
hold(axisHandle,"on");
plot3(trajEstScaled(1:numCam,1),trajEstScaled(1:numCam,2),trajEstScaled(1:numCam,3),'r.-','Parent',axisHandle,'LineWidth',1,'MarkerSize',1);
if scaleUsingGroundTruth
    legend(axisHandle, 'Ground Truth Trajectory','Estimated Trajectory scaled using ground truth');
else
    legend(axisHandle, 'Ground Truth Trajectory','Estimated Trajectory');
end
hold(axisHandle,"off");
set(axisHandle, 'Visible', 'on');
drawnow;
end