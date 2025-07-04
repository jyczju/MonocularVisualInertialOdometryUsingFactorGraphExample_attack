function axisHandle = helperVisualizeTrajectory(axisHandle, fManager, vSet, removedFrameIds)
%helperVisualizeTrajectory helper to visualize the estimated trajectory and
%   current sliding window.
%
%   This is an example helper function that is subject to change or removal
%   in future releases.

%   Copyright 2022 The MathWorks, Inc.

if isempty(axisHandle)
    % default axis limits
    axisLimits = [-4 7 -8 3 -3 1];
    % create an axis in new figure if not specified
    axisHandle = axes(figure, 'Visible','on');
    % create multiple plots on the same axis for quick update later
    hold(axisHandle,"on");
    grid(axisHandle, "on");
    xlim(axisHandle, axisLimits(1:2));
    ylim(axisHandle, axisLimits(3:4));
    zlim(axisHandle, axisLimits(5:6));
    % create line plot to visualize estimated trajectory
    plot3(0,0,0,'r','Parent',axisHandle,'LineWidth',1);
    % create a line plot for visualizing sliding window
    plot3(0,0,0,'b','Parent',axisHandle,'LineWidth',3);
    % create pose plot to visualize UAV at the end of sliding window
    poseplot(axisHandle, "ENU","Position",[0,0,0],"Orientation",eye(3),'ScaleFactor',0.005, ...
        'MeshFileName',"multirotor.stl");
    hold(axisHandle,"off");
else
    % get sliding window viewIds
    slvi = getSlidingWindowIDs(fManager);
    % compute all key frame view ids
    aid = vSet.Views.ViewId;
    [~,slv] = intersect(aid, slvi);
    [~, kfid] = intersect(aid, removedFrameIds);
    kfInd = true(length(aid),1);
    kfInd(kfid) = false;
    % get all frame poses
    p = poses(vSet);
    tri = cat(1,p.AbsolutePose.Translation);
    % visualize estimated trajectory
    set(axisHandle.Children(3), 'XData', tri(kfInd,1), 'YData', tri(kfInd,2), 'ZData', tri(kfInd,3));
    % visualize sliding window frames
    set(axisHandle.Children(2), 'XData', tri(slv,1), 'YData', tri(slv,2), 'ZData', tri(slv,3));
    % visualize the UAV at the end of sliding window
    set(axisHandle.Children(1), "Position", tri(slv(end),1:3));
    set(axisHandle, 'Visible', 'on');
    view(axisHandle, 36, 40);
    title(axisHandle, 'Estimated Trajectory')
    legend(axisHandle, {'Estimated Trajectory','Sliding Window Frames','Most Recent Frame'},"AutoUpdate","off", ...
        "Location","southwest");
    drawnow;
end
end