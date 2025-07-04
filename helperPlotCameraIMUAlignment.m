function helperPlotCameraIMUAlignment(data,camPoses,scale,allFrameIds)
% helperPlotCameraIMUAlignment plots the camera-IMU alignment
%
%   This is an example helper function that is subject to change or removal 
%   in future releases.

%   Copyright 2023 The MathWorks, Inc.

p1 = data.camToIMUTransform.transform(vertcat(camPoses.AbsolutePose.Translation));
axAlign = axes(figure); %#ok
g1 = data.gTruth(allFrameIds(camPoses.ViewId),1:3);
plot3(g1(:,1),g1(:,2),g1(:,3),"g",Parent=axAlign);
hold(axAlign,"on")
plot3(p1(:,1),p1(:,2),p1(:,3),"b",Parent=axAlign);
plot3(scale*p1(:,1),scale*p1(:,2),scale*p1(:,3),"r",Parent=axAlign);
xlim(axAlign,[-0.15 0.42]);ylim(axAlign,[-0.03 0.16]);zlim(axAlign,[-0.8 0.15]); 
view(axAlign,[1.21 -0.72]);
hold(axAlign,"off")
legend(axAlign,"Ground Truth","Estimated trajectory before alignment","Estimated trajectory after alignment")
title("Camera-IMU Alignment")
drawnow
end