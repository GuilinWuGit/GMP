function out = pathBacktrackSampler(path, hitSegIdx, kDepth, backtrackStepM)
% pathBacktrackSampler - 沿路径弧长从碰撞段向起点回溯 kDepth*backtrackStepM，采样位置与切向
%
% 输入：
%   path           - [N×3] 路径折线
%   hitSegIdx      - 碰撞扫描时使用的路径段起点索引（1..N-1）
%   kDepth         - 非负整数，回溯深度（与 scan 步长相乘的倍数）
%   backtrackStepM - 每级回溯的弧长（m），通常与 sampleStepForP0 一致
%
% 输出 out 结构体字段：
%   position       - [1×3] 采样点
%   direction      - [1×3] 单位切向
%   targetArcLength- 采样弧长坐标
%   sHit           - 命中段起点的弧长
%   segmentIdx     - 采样点所在段左端点索引

    out = struct('position', [], 'direction', [], 'targetArcLength', nan, ...
        'sHit', nan, 'segmentIdx', 0);

    if nargin < 4 || isempty(path) || size(path, 1) < 2
        return;
    end
    if nargin < 3 || isempty(kDepth)
        kDepth = 0;
    end
    if isempty(backtrackStepM) || backtrackStepM < 1e-9
        backtrackStepM = 20;
    end

    segLens = vecnorm(diff(path, 1, 1), 2, 2);
    arcLen = [0; cumsum(segLens)];
    totalLen = arcLen(end);
    if totalLen < 1e-9
        return;
    end

    hi = max(1, min(hitSegIdx, size(path, 1) - 1));
    sHit = arcLen(hi);
    sTarget = max(0, sHit - kDepth * backtrackStepM);

    [pos, tanVec, segIdx] = samplePathAtArcLengthInternal(path, arcLen, sTarget);

    out.position = pos;
    out.direction = tanVec;
    out.targetArcLength = sTarget;
    out.sHit = sHit;
    out.segmentIdx = segIdx;
end

function [pos, tanVec, segIdx] = samplePathAtArcLengthInternal(path, arcLen, sQuery)
    pos = path(1, :);
    tanVec = path(2, :) - path(1, :);
    segIdx = 1;
    N = size(path, 1);
    if N < 2
        tanVec = [1, 0, 0];
        return;
    end
    totalLen = arcLen(end);
    s = max(0, min(sQuery, totalLen));
    i = find(arcLen <= s, 1, 'last');
    if isempty(i)
        i = 1;
    end
    segIdx = i;
    if i >= N
        pos = path(end, :);
        tanVec = path(end, :) - path(end - 1, :);
        segIdx = N - 1;
    else
        denom = max(arcLen(i + 1) - arcLen(i), 1e-12);
        t = (s - arcLen(i)) / denom;
        t = max(0, min(1, t));
        pos = path(i, :) + t * (path(i + 1, :) - path(i, :));
        tanVec = path(i + 1, :) - path(i, :);
    end
    nv = norm(tanVec);
    if nv < 1e-9
        tanVec = [1, 0, 0];
    else
        tanVec = tanVec / nv;
    end
end
