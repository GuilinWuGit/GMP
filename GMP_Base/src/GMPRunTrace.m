classdef GMPRunTrace < handle
    % GMPRunTrace - 几何冲突消解主循环的运行轨迹记录（轻量）
    %
    % 用于统一记录：外层迭代、扫描步、碰撞索引、回溯 k、重构是否成功等。

    properties
        iterations   % cell，每个元素为一轮迭代的 struct
        current      % 当前迭代正在填充的 struct（内部使用）
    end

    methods
        function obj = GMPRunTrace()
            obj.iterations = {};
            obj.current = [];
        end

        function startIteration(obj, iterIdx, pathLengthBefore)
            obj.current = struct();
            obj.current.iterIdx = iterIdx;
            obj.current.pathLengthBefore = pathLengthBefore;
            obj.current.scanNumIndices = 0;
            obj.current.hitScanIdx = 0;
            obj.current.hitPathSegIdx = 0;
            obj.current.hitLoopIdx = 0;
            obj.current.hasCollision = false;
            obj.current.zoneId = [];
            obj.current.backtrackKAttempts = [];
            obj.current.usedBacktrackK = [];
            obj.current.reconstructionSuccess = false;
            obj.current.pathLengthAfter = nan;
            obj.current.failureReason = '';
        end

        function recordScan(obj, scanMeta)
            % scanMeta: struct，字段 numScanIndices, hitScanIdx, hitPathSegIdx, hitLoopIdx,
            %            hasCollision, zoneId（可选）
            if isempty(obj.current)
                return;
            end
            if isfield(scanMeta, 'numScanIndices')
                obj.current.scanNumIndices = scanMeta.numScanIndices;
            end
            if isfield(scanMeta, 'hitScanIdx')
                obj.current.hitScanIdx = scanMeta.hitScanIdx;
            end
            if isfield(scanMeta, 'hitPathSegIdx')
                obj.current.hitPathSegIdx = scanMeta.hitPathSegIdx;
            end
            if isfield(scanMeta, 'hitLoopIdx')
                obj.current.hitLoopIdx = scanMeta.hitLoopIdx;
            end
            if isfield(scanMeta, 'hasCollision')
                obj.current.hasCollision = scanMeta.hasCollision;
            end
            if isfield(scanMeta, 'zoneId')
                obj.current.zoneId = scanMeta.zoneId;
            end
        end

        function appendBacktrackAttempt(obj, kBt)
            if isempty(obj.current)
                return;
            end
            obj.current.backtrackKAttempts(end+1, 1) = kBt; %#ok<AGROW>
        end

        function finishIteration(obj, reconstructionSuccess, usedBacktrackK, pathLengthAfter, failureReason)
            if isempty(obj.current)
                return;
            end
            obj.current.reconstructionSuccess = reconstructionSuccess;
            if nargin >= 3 && ~isempty(usedBacktrackK)
                obj.current.usedBacktrackK = usedBacktrackK;
            end
            if nargin >= 4 && ~isempty(pathLengthAfter)
                obj.current.pathLengthAfter = pathLengthAfter;
            end
            if nargin >= 5 && ~isempty(failureReason)
                obj.current.failureReason = failureReason;
            end
            obj.iterations{end+1, 1} = obj.current; %#ok<AGROW>
            obj.current = [];
        end

        function s = toStruct(obj)
            s = struct();
            s.iterations = obj.iterations;
            s.numIterationsLogged = numel(obj.iterations);
        end
    end
end
