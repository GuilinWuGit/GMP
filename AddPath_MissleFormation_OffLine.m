%% ���������ù���·����������Ϻ󣬺��Ĵ����ļ�·���µ������ļ������ɱ���·���ĳ������û���á�
% 添加路径：获取当前文件所在路径，并将该路径下的所有子文件夹添加到MATLAB路径中
% 兼容 App Designer 静态工作区：使用 mfilename('fullpath') 而不是 which
% 注意：不执行 clear，避免清除 App Designer 回调函数中的 app 变量

% clc;  % 注释掉，避免清除命令窗口（可选）
% clear;  % 注释掉，避免清除工作空间变量（包括 app）
% close all;  % 注释掉，避免关闭所有图形窗口（可能影响 App Designer）

try
    % 方法1：使用 mfilename 获取当前文件路径（适用于脚本文件）
    file = mfilename('fullpath');
    [filepath, ~, ~] = fileparts(file);
    p = genpath(filepath);
    addpath(p);
catch
    % 方法2：如果方法1失败，尝试使用 which（可能在某些环境中失败）
    try
        file = which('AddPath_MissleFormation_OffLine');
        if ~isempty(file)
            [filepath, ~, ~] = fileparts(file);
            p = genpath(filepath);
            addpath(p);
        end
    catch
        % 方法3：如果都失败，使用相对路径（假设当前工作目录正确）
        % 这里不做任何操作，因为路径可能已经在启动时添加
        warning('AddPath_MissleFormation_OffLine: 无法自动添加路径，请确保路径已正确设置');
    end
end