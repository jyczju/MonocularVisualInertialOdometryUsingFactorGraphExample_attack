function vioData = helperDownloadVIOData()
% helperDownloadData downloads the data set from the specified URL to the
% specified output folder.
%
%   This is an example helper function that is subject to change or removal 
%   in future releases.

%   Copyright 2023 The MathWorks, Inc.

% vioDataTarFile =  matlab.internal.examples.downloadSupportFile(...
%     'shared_nav_vision/data','BlackbirdVIOData.tar');
% 
% % Extract the file.
% outputFolder = fileparts(vioDataTarFile);
% if (~exist(fullfile(outputFolder,"BlackbirdVIOData"),"dir"))
%     untar(vioDataTarFile,outputFolder);
% end
% 
% vioData = load(fullfile(outputFolder,"BlackbirdVIOData","data.mat"));

vioData = load("./BlackbirdVIOData/att_data_c02.mat"); % 攻击数据
% vioData = load("./BlackbirdVIOData/data.mat"); % 原始数据
end
