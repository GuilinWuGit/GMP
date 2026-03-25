classdef GMPGeometricConflictOrchestrator < handle
    % GMPGeometricConflictOrchestrator - 几何冲突消解主循环编排器
    %
    % 职责：外层迭代(maxIterations) -> 沿路径扫描碰撞 -> 回溯深度(k) -> 重构 -> 拼接路径
    % 依赖：GMPPlanner, GMPCollisionDetector, GMPReconstructionStrategy（由外部构造注入）

    properties
        planner
        collisionDetector
        reconstructionStrategy
        verbose logical = false
    end

    methods
        function obj = GMPGeometricConflictOrchestrator(planner, collisionDetector, reconstructionStrategy, varargin)
            obj.planner = planner;
            obj.collisionDetector = collisionDetector;
            obj.reconstructionStrategy = reconstructionStrategy;
            for i = 1:2:length(varargin)
                if strcmpi(varargin{i}, 'verbose')
                    obj.verbose = logical(varargin{i+1});
                end
            end
        end

        function [out, trace, dynHandles] = run(obj, xStart, xGoal, initialPath, opts, dynHandlesIn)
            % run - 执行完整几何冲突消解主循环
            %
            % opts 结构体字段（常用）：
            %   maxIterations, maxBacktrackDepth, backtrackStepM
            %   scanVizCfg - 扫描可视化：enable, ax, scenarioName, scanPlayback,
            %                fovParams, xRange, yRange, zRange, vizUpdateFcn（function_handle，签名与 tests 中 updateDynamicVisualization 一致）
            %   pauseAfterCollisionDetect - 碰撞帧后暂停秒数（默认 0.3）
            %   pauseAfterReconstruction - 重构帧后暂停秒数（默认 0.5）
            %
            % 配置可与 section5_setup.geometricConflict（Step1 生成）对齐。
            %
            % dynHandlesIn：动态图句柄（可 []），与 vizUpdateFcn 配合使用

            if nargin < 6
                dynHandlesIn = struct();
            end
            dynHandles = dynHandlesIn;

            out = struct();
            out.success = false;
            out.planningSuccess = false;
            out.currentPath = initialPath;
            out.path_final = [];
            out.reconstructionCount = 0;
            out.pathSegments = {};
            out.failureReason = '';
            out.firstCollisionInfo = [];
            out.path_reconstructed_first = [];

            trace = GMPRunTrace();

            maxReconstructionIterations = 10;
            if isfield(opts, 'maxIterations') && ~isempty(opts.maxIterations)
                maxReconstructionIterations = opts.maxIterations;
            end
            maxBacktrackDepthRecon = 4;
            if isfield(opts, 'maxBacktrackDepth') && ~isempty(opts.maxBacktrackDepth)
                maxBacktrackDepthRecon = opts.maxBacktrackDepth;
            end
            backtrackStepM = 20;
            if isfield(opts, 'backtrackStepM') && ~isempty(opts.backtrackStepM)
                backtrackStepM = opts.backtrackStepM;
            end

            pauseColl = 0.3;
            if isfield(opts, 'pauseAfterCollisionDetect')
                pauseColl = opts.pauseAfterCollisionDetect;
            end
            pauseRecon = 0.5;
            if isfield(opts, 'pauseAfterReconstruction')
                pauseRecon = opts.pauseAfterReconstruction;
            end

            currentPath = initialPath;
            currentState = xStart;
            out.pathSegments{end+1} = currentPath;

            reconstructionCount = 0;
            planningSuccess = false;
            scanVizCfg = struct('enable', false);
            if isfield(opts, 'scanVizCfg') && ~isempty(opts.scanVizCfg)
                scanVizCfg = opts.scanVizCfg;
            end

            for iter = 1:maxReconstructionIterations
                pathLenBefore = pathPolylineLength(currentPath);
                trace.startIteration(iter, pathLenBefore);

                fprintf('      [Iteration %d/%d] Collision detection ...\n', iter, maxReconstructionIterations);
                fprintf('        → Using path-wise collision scan based on GMPCollisionDetector.detectCollision()\n');
                fprintf('        → Scan policy: move P0 along the current path and check local FOV intersections\n');

                scanVizCfg.iter = iter;
                scanVizCfg.path_current = currentPath;

                [hasCollision, collisionInfo, scanPos, scanDir, hitScanIdx, hitPathSegIdx, dynHandles, scanMeta] = ...
                    obj.scanCollisionAlongPath_(obj.collisionDetector, currentPath, currentState(4:6), scanVizCfg, dynHandles);

                trace.recordScan(scanMeta);

                currentPos = scanPos;
                currentDir = scanDir;

                if ~hasCollision
                    planningSuccess = true;
                    out.planningSuccess = true;
                    out.success = true;
                    fprintf('        ✓ No collision detected - Planning successful!\n');
                    fprintf('    ✓ Planning completed after %d reconstruction(s)\n', reconstructionCount);
                    trace.finishIteration(true, [], pathPolylineLength(currentPath), '');
                    break;
                end

                if iter == 1
                    out.firstCollisionInfo = collisionInfo;
                    fprintf('        → Collision detected at P_hit = [%.1f, %.1f, %.1f] m\n', ...
                        collisionInfo.hitPoint(1), collisionInfo.hitPoint(2), collisionInfo.hitPoint(3));
                    fprintf('        → Zone ID: %d\n', collisionInfo.zoneId);
                else
                    fprintf('        → Collision still exists at iteration %d\n', iter);
                end

                scenarioName = 'simple';
                if isfield(scanVizCfg, 'scenarioName')
                    scenarioName = scanVizCfg.scenarioName;
                end
                baseFig = gmpScenarioFigureBase_(scenarioName);
                figTitle = sprintf('%s - Collision Detection (Iteration %d)', baseFig, iter);
                if isfield(scanVizCfg, 'enable') && scanVizCfg.enable && isfield(scanVizCfg, 'vizUpdateFcn') ...
                        && ~isempty(scanVizCfg.vizUpdateFcn)
                    dynHandles = scanVizCfg.vizUpdateFcn(scanVizCfg.ax, dynHandles, ...
                        'path_current', currentPath, ...
                        'currentPos', currentPos, 'currentDir', currentDir, ...
                        'hasCollision', hasCollision, 'collisionInfo', collisionInfo, ...
                        'fovParams', scanVizCfg.fovParams, ...
                        'xRange', scanVizCfg.xRange, 'yRange', scanVizCfg.yRange, 'zRange', scanVizCfg.zRange, ...
                        'title', figTitle);
                    drawnow;
                    pause(pauseColl);
                end

                fprintf('      [Iteration %d] Morphology reconstruction ...\n', iter);
                fprintf('        → Using GMPReconstructionStrategy.reconstructMorphology()\n');
                fprintf('        → Process: Extract contour → Select control point → Generate 2 segments\n');
                fprintf('        → Backtrack policy: try k=0..%d (each step = %.1f m along path arc)\n', ...
                    maxBacktrackDepthRecon, backtrackStepM);

                speedMag = max(norm(currentState(4:6)), 1e-3);
                contourPointsForRecon = [];
                if isfield(collisionInfo, 'contourPoints') && ~isempty(collisionInfo.contourPoints)
                    contourPointsForRecon = collisionInfo.contourPoints;
                end

                path_reconstructed = [];
                success_recon = false;
                debugInfo = struct();
                usedK = [];

                hitIdx = hitPathSegIdx;
                if isempty(hitIdx) || hitIdx < 1
                    hitIdx = 1;
                end

                for kBt = 0:maxBacktrackDepthRecon
                    trace.appendBacktrackAttempt(kBt);

                    if kBt == 0
                        posBt = currentPos;
                        dirBt = currentDir;
                    else
                        bt = pathBacktrackSampler(currentPath, hitIdx, kBt, backtrackStepM);
                        posBt = bt.position;
                        dirBt = bt.direction;
                    end

                    currentStateForRecon = [posBt, dirBt * speedMag];
                    fprintf('        · Reconstruct attempt k=%d/%d, start pos [%.1f, %.1f, %.1f]\n', ...
                        kBt, maxBacktrackDepthRecon, posBt(1), posBt(2), posBt(3));

                    [path_reconstructed, success_recon, debugInfo] = obj.reconstructionStrategy.reconstructMorphology( ...
                        collisionInfo, currentStateForRecon, xGoal, obj.planner, ...
                        'contourPoints3D', contourPointsForRecon, ...
                        'currentPath', currentPath);

                    if success_recon && ~isempty(path_reconstructed)
                        usedK = kBt;
                        if kBt > 0
                            fprintf('        ✓ Reconstruction succeeded after backtrack k=%d\n', kBt);
                        end
                        break;
                    end
                end

                if ~success_recon || isempty(path_reconstructed)
                    out.failureReason = sprintf('Reconstruction failed at iteration %d (tried k=0..%d)', ...
                        iter, maxBacktrackDepthRecon);
                    fprintf('        ✗ Reconstruction failed at iteration %d (exhausted backtrack depths)\n', iter);
                    trace.finishIteration(false, [], pathLenBefore, out.failureReason);
                    break;
                end

                reconstructionCount = reconstructionCount + 1;
                out.reconstructionCount = reconstructionCount;
                if iter == 1
                    out.path_reconstructed_first = path_reconstructed;
                end

                obj.printDebugInfo_(debugInfo);

                if size(path_reconstructed, 1) >= 2
                    reconLen = sum(vecnorm(diff(path_reconstructed, 1, 1), 2, 2));
                    fprintf('        ✓ Reconstruction successful: new path length = %.1f m\n', reconLen);
                end

                contourPoints = [];
                if isfield(collisionInfo, 'contourPoints') && ~isempty(collisionInfo.contourPoints)
                    contourPoints = collisionInfo.contourPoints;
                end
                baseFigR = gmpScenarioFigureBase_(scenarioName);
                figTitleR = sprintf('%s - Morphology Reconstruction (Iteration %d)', baseFigR, iter);
                selectedCPPlot = [];
                finalCPPlot = [];
                candidateCPPlot = [];
                if ~isempty(debugInfo)
                    if isfield(debugInfo, 'selectedControlPoint') && ~isempty(debugInfo.selectedControlPoint)
                        selectedCPPlot = debugInfo.selectedControlPoint;
                    end
                    if isfield(debugInfo, 'controlPointCandidates') && ~isempty(debugInfo.controlPointCandidates)
                        candidateCPPlot = debugInfo.controlPointCandidates;
                    end
                    if isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)
                        cpFinal = debugInfo.finalControlPoint;
                        if isstruct(cpFinal) && isfield(cpFinal, 'position') && numel(cpFinal.position) >= 3
                            finalCPPlot = cpFinal.position;
                        elseif isnumeric(cpFinal) && numel(cpFinal) >= 3
                            finalCPPlot = cpFinal;
                        end
                    end
                end

                if isfield(scanVizCfg, 'enable') && scanVizCfg.enable && isfield(scanVizCfg, 'vizUpdateFcn') ...
                        && ~isempty(scanVizCfg.vizUpdateFcn)
                    dynHandles = scanVizCfg.vizUpdateFcn(scanVizCfg.ax, dynHandles, ...
                        'path_current', currentPath, ...
                        'currentPos', currentPos, 'currentDir', currentDir, ...
                        'hasCollision', true, 'collisionInfo', collisionInfo, ...
                        'path_reconstructed', path_reconstructed, ...
                        'contourPoints', contourPoints, ...
                        'path_segments', out.pathSegments, ...
                        'controlPointCandidates', candidateCPPlot, ...
                        'selectedControlPoint', selectedCPPlot, ...
                        'finalControlPoint', finalCPPlot, ...
                        'fovParams', scanVizCfg.fovParams, ...
                        'xRange', scanVizCfg.xRange, 'yRange', scanVizCfg.yRange, 'zRange', scanVizCfg.zRange, ...
                        'title', figTitleR);
                    drawnow;
                    pause(pauseRecon);
                end

                fprintf('        → Updating current path for next iteration (keep prefix to current point + reconstructed suffix) ...\n');
                if ~isempty(currentPos) && size(currentPath, 1) >= 2
                    [~, currentIdx] = min(vecnorm(currentPath - currentPos, 2, 2));
                    currentIdx = max(2, min(currentIdx, size(currentPath, 1)));
                    prefixPath = currentPath(1:currentIdx, :);

                    if size(path_reconstructed, 1) >= 2
                        if norm(prefixPath(end, :) - path_reconstructed(1, :)) < 1e-6
                            currentPath = [prefixPath(1:end-1, :); path_reconstructed];
                        else
                            currentPath = [prefixPath; path_reconstructed];
                        end
                    else
                        currentPath = prefixPath;
                    end
                else
                    currentPath = path_reconstructed;
                end

                out.pathSegments{end+1} = path_reconstructed;
                out.currentPath = currentPath;

                pathLenAfter = pathPolylineLength(currentPath);
                trace.finishIteration(true, usedK, pathLenAfter, '');
            end

            out.currentPath = currentPath;
            out.reconstructionSuccess = planningSuccess;
            if planningSuccess
                out.path_final = currentPath;
                out.success = true;
            elseif isempty(out.failureReason)
                out.failureReason = sprintf('Planning failed after %d reconstructions', out.reconstructionCount);
            end
        end

        function printDebugInfo_(obj, debugInfo) %#ok<INUSD>
            if isempty(debugInfo)
                return;
            end
            if isfield(debugInfo, 'selectedControlPoint') && ~isempty(debugInfo.selectedControlPoint)
                cpSel = debugInfo.selectedControlPoint;
                if isnumeric(cpSel) && numel(cpSel) >= 3
                    fprintf('        · Selected contour control point: [%.2f, %.2f, %.2f]\n', ...
                        cpSel(1), cpSel(2), cpSel(3));
                end
            end
            if isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)
                cpFinal = debugInfo.finalControlPoint;
                if isstruct(cpFinal) && isfield(cpFinal, 'position') && numel(cpFinal.position) >= 3
                    fprintf('        · Final control point (with safety offset): [%.2f, %.2f, %.2f]\n', ...
                        cpFinal.position(1), cpFinal.position(2), cpFinal.position(3));
                    if isfield(cpFinal, 'direction') && numel(cpFinal.direction) >= 3
                        fprintf('        · Final control direction: [%.3f, %.3f, %.3f]\n', ...
                            cpFinal.direction(1), cpFinal.direction(2), cpFinal.direction(3));
                    end
                elseif isnumeric(cpFinal) && numel(cpFinal) >= 3
                    fprintf('        · Final control point (with safety offset): [%.2f, %.2f, %.2f]\n', ...
                        cpFinal(1), cpFinal(2), cpFinal(3));
                end
            end
            if isfield(debugInfo, 'controlPointCandidates') && ~isempty(debugInfo.controlPointCandidates)
                cands = debugInfo.controlPointCandidates;
                if isnumeric(cands)
                    fprintf('        · Control point candidates: %d\n', size(cands, 1));
                end
            end
        end

        function [hasCollision, collisionInfo, scanPos, scanDir, hitScanIdx, hitPathSegIdx, dynHandles, scanMeta] = ...
                scanCollisionAlongPath_(obj, collisionDetector, path, fallbackVel, scanVizCfg, dynHandles) %#ok<INUSD>
            hasCollision = false;
            collisionInfo = struct('hitPoint', [], 'zoneId', [], 'pathDirAtHit', [], ...
                'surfaceOverlapVoxels', [], 'overlapVoxels', []);
            scanPos = [];
            scanDir = [];
            hitScanIdx = 0;
            hitPathSegIdx = 0;
            scanMeta = struct('numScanIndices', 0, 'hitScanIdx', 0, 'hitPathSegIdx', 0, ...
                'hitLoopIdx', 0, 'hasCollision', false, 'zoneId', []);

            if nargin < 5 || isempty(scanVizCfg)
                scanVizCfg = struct('enable', false);
            end

            if isempty(path) || size(path, 1) < 2
                return;
            end

            N = size(path, 1);
            segLens = vecnorm(diff(path, 1, 1), 2, 2);
            arcLen = [0; cumsum(segLens)];
            totalLen = arcLen(end);
            if totalLen < 1e-6
                return;
            end

            scanStepDist = 20;
            if isprop(collisionDetector, 'sampleStepForP0') && ~isempty(collisionDetector.sampleStepForP0) ...
                    && collisionDetector.sampleStepForP0 > 1e-6
                scanStepDist = collisionDetector.sampleStepForP0;
            end
            targetS = (0:scanStepDist:totalLen).';
            if targetS(end) < totalLen
                targetS(end+1, 1) = totalLen; %#ok<AGROW>
            end
            if numel(targetS) > 180
                targetS = linspace(0, totalLen, 180).';
            end

            scanIndices = zeros(numel(targetS), 1);
            for k = 1:numel(targetS)
                scanIndices(k) = find(arcLen >= targetS(k), 1, 'first');
            end
            scanIndices = unique(min(max(scanIndices, 1), N-1), 'stable');
            scanMeta.numScanIndices = numel(scanIndices);

            useViz = isfield(scanVizCfg, 'enable') && scanVizCfg.enable && ...
                isfield(scanVizCfg, 'vizUpdateFcn') && ~isempty(scanVizCfg.vizUpdateFcn);

            for kk = 1:numel(scanIndices)
                idx = scanIndices(kk);
                P0 = path(idx, :);
                dirVec = path(idx+1, :) - path(idx, :);
                if norm(dirVec) < 1e-9
                    dirVec = fallbackVel;
                end
                if norm(dirVec) < 1e-9
                    dirVec = [1, 0, 0];
                end
                d0 = dirVec / norm(dirVec);

                subPath = path(idx:end, :);
                [hit, info] = collisionDetector.detectCollision(subPath, P0, d0);

                if useViz
                    scen = 'simple';
                    if isfield(scanVizCfg, 'scenarioName') && ~isempty(scanVizCfg.scenarioName)
                        scen = scanVizCfg.scenarioName;
                    end
                    baseScan = gmpScenarioFigureBase_(scen);
                    figTitle_scan = sprintf('%s - Collision Scan (Iter %d, step %d/%d)', ...
                        baseScan, scanVizCfg.iter, kk, numel(scanIndices));
                    dynHandles = scanVizCfg.vizUpdateFcn(scanVizCfg.ax, dynHandles, ...
                        'path_current', scanVizCfg.path_current, ...
                        'currentPos', P0, 'currentDir', d0, ...
                        'hasCollision', hit, 'collisionInfo', info, ...
                        'fovParams', scanVizCfg.fovParams, ...
                        'xRange', scanVizCfg.xRange, 'yRange', scanVizCfg.yRange, 'zRange', scanVizCfg.zRange, ...
                        'title', figTitle_scan);
                    if isfield(scanVizCfg, 'scanPlayback') && isfield(scanVizCfg.scanPlayback, 'enableStepByStep') ...
                            && scanVizCfg.scanPlayback.enableStepByStep
                        drawnow;
                        pause(scanVizCfg.scanPlayback.pauseSeconds);
                        if hit && isfield(scanVizCfg.scanPlayback, 'pauseOnCollisionSeconds')
                            pause(scanVizCfg.scanPlayback.pauseOnCollisionSeconds);
                        end
                    else
                        drawnow limitrate;
                    end
                end

                if hit
                    hasCollision = true;
                    collisionInfo = info;
                    scanPos = P0;
                    scanDir = d0;
                    hitScanIdx = kk;
                    hitPathSegIdx = idx;
                    scanMeta.hitScanIdx = hitScanIdx;
                    scanMeta.hitPathSegIdx = hitPathSegIdx;
                    scanMeta.hitLoopIdx = kk;
                    scanMeta.hasCollision = true;
                    if isfield(info, 'zoneId')
                        scanMeta.zoneId = info.zoneId;
                    end
                    return;
                end
            end

            scanPos = path(1, :);
            dir0 = path(2, :) - path(1, :);
            if norm(dir0) < 1e-9
                dir0 = fallbackVel;
            end
            if norm(dir0) < 1e-9
                dir0 = [1, 0, 0];
            end
            scanDir = dir0 / norm(dir0);
            scanMeta.hasCollision = false;
        end
    end
end

function base = gmpScenarioFigureBase_(scenarioName)
    % 与 Step3 等传入的 scenarioName 对齐：'simple'/'complex' 保留原 Figure 3/4 文案；否则为自定义标签（如 Level 1）
    if nargin < 1 || isempty(scenarioName)
        scenarioName = 'simple';
    end
    if strcmpi(scenarioName, 'simple')
        base = 'Figure 3: Simple Scenario';
    elseif strcmpi(scenarioName, 'complex')
        base = 'Figure 4: Complex Scenario';
    else
        base = sprintf('Figure 3: %s', char(scenarioName));
    end
end

function L = pathPolylineLength(path)
    if isempty(path) || size(path, 1) < 2
        L = 0;
        return;
    end
    L = sum(vecnorm(diff(path, 1, 1), 2, 2));
end
