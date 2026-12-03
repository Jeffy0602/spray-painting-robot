function out = calibrate_ppc(xmlFile, opts)
%CALIBRATE_PPC  Estimate the optimal PULLEY_PER_CODE from a calibration XML.
%
%   out = CALIBRATE_PPC()
%   out = CALIBRATE_PPC(xmlFile)
%   out = CALIBRATE_PPC(xmlFile, opts)
%
% Reads a pull-wire calibration file written by the teach pendant (for
% example 202610201340.xml) and returns the best-fit PULLEY_PER_CODE.
%
% MODEL
%   r_in = s * c_in + L_i
%   r_in = | R^T ( p_n - t ) - a_i |          (a_i = anchor of wire i)
% where
%   c_in  encoder segment length of wire i at point n  (<position_lenN>)
%   L_i   constant external line length of wire i
%   a_i   anchor positions, fixed by the firmware (nominal triangle)
%   R,t   hand-eye, p_robot = R*q_sensor + t
%   s     PPC_true / PPC_nominal
%
% KEY PROPERTY
%   L_i is a free parameter, so a constant offset in the external line
%   length cannot bias s.  It only shifts the fitted L.  This is why the
%   15 mm difference between the XML line_len and a hand measurement does
%   not change the PPC at all.
%
% ESTIMATOR
%   Joint least squares in LENGTH space (the measurement noise lives in the
%   encoder, not in the robot position):
%
%       min over (w, t, s, L)  sum_in [ s*c_in + L_i - d_in(w,t) ]^2
%
%   w is a rotation vector (Rodrigues), d_in is computed with the nominal
%   anchor triangle that the firmware itself uses:
%       A = (-sqrt(3)/2*Ld, 0, 0), B = (0, +Ld/2, 0), C = (0, -Ld/2, 0)
%   Solved with a Levenberg-Marquardt iteration and a numerical Jacobian.
%   Anchors are NOT freed by default: the answer is the PPC that is correct
%   for the triangle actually running in the GD32.
%
% OPTIONS (all optional, defaults in brackets)
%   opts.ppcNominal     PPC used to produce <position_len>   [0.0492480]
%                       MUST equal the PULLEY_PER_CODE that was in the
%                       firmware when this xml was recorded.  A wrong value
%                       biases the answer by the same ratio (0.0492480 vs
%                       0.0493916 = 0.29 % = 1.7 mm over 600 mm).
%   opts.refineAnchors  also fit the anchor triangle shape   [false]
%                       Set it to true to reproduce calibrate_anchors.m
%                       (same model -> same PPC).
%   opts.fixedL         evaluate a given external-line triple [ [] = fit ]
%                       L = [L1 L2 L3] in mm.  When set, L is held fixed
%                       and only [w t s] are solved.  Use it to score a
%                       candidate (e.g. the values currently in the FPGA).
%
%   IMPORTANT: L is a gauge with the hand-eye translation, so the free-L
%   fit answers "what if L were 402".  If the machine's external lengths
%   are fixed by the hardware, pass them as opts.fixedL; only then is the
%   returned PPC the one to burn into the firmware.  The two gauges differ
%   by ~0.07 % in PPC.
%   opts.plot           draw diagnostic figures              [true]
%   opts.verbose        print the report                     [true]
%   opts.maxIter        max LM iterations                    [200]
%   opts.minAbsDd       min |d_in - d_ik| for pair ratios    [200] mm
%
% OUTPUT (struct)
%   .s            relative scale, PPC_true / ppcNominal
%   .ppc          recommended PULLEY_PER_CODE  [mm/count]
%   .sPerWire     scale estimated on each wire separately
%   .lineLenFitted  L_i of the fit (informational, not a calibration input)
%   .lineLenRel     fitted L_i minus their mean: the only part the data
%                   determines.  The common level trades with the anchor
%                   geometry and must come from a physical measurement.
%   .anchors      anchor triangle used (3x3, rows A,B,C)
%   .R,.t         hand-eye fitted in position space, p_robot = R*q + t
%   .rmsLength / .maxLength        length-space residuals  [mm]
%   .rmsPosition / .maxPosition    position residuals after rigid fit [mm]
%   .sLOO         leave-one-point-out scale estimates
%   .verdict      'KEEP' | 'UPDATE' | 'REJECT'
%
% Decision rule (factory policy):
%   per-wire spread > 0.05%   -> REJECT (sensor / wire problem, not PPC)
%   |s-1| < 0.1%              -> KEEP   (current value is fine)
%   otherwise                 -> UPDATE
%
% Example
%   out = calibrate_ppc('202610201340.xml');
%   fprintf('新的 PULLEY_PER_CODE = %.7f\n', out.ppc);
%
% No toolbox is required (xmlread, svd, fminsearch are base MATLAB).

% ---------------------------------------------------------------- inputs
if nargin < 1 || isempty(xmlFile)
    d = dir('*.xml');
    if isempty(d)
        error('calibrate_ppc:noFile', ...
              '未找到指定xml文件。');
    end
    [~, ix] = max([d.datenum]);
    xmlFile = d(ix).name;
    fprintf('使用文件 %s\n', xmlFile);
end
if nargin < 2 || isempty(opts), opts = struct(); end
opts = fillOpts(opts);

% ----------------------------------------------------------------- parse
C = parseXml(xmlFile);
N = size(C.P, 1);
if N < 6
    error('calibrate_ppc:tooFewPoints', ...
          '至少需要 6 个标定点，实际只有 %d 个。', N);
end

A = anchorsNominal(C.sensorDis);

% -------------------------------------------- self check vs the firmware
% The XML also stores the firmware trilateration result (sprag_pointN).
% Rebuilding it from position_len + line_len proves that the parser, the
% trilateration and the anchor convention all match the GD32 code.
qChk  = trilat(A, C.Cenc + repmat(C.lineLen, N, 1));
okChk = all(isfinite(qChk), 2) & all(isfinite(C.sprag), 2);
if any(okChk)
    eChk    = sqrt(sum((qChk(okChk,:) - C.sprag(okChk,:)).^2, 2));
    chkMax  = max(eChk);
    chkMean = mean(eChk);
else
    chkMax = NaN; chkMean = NaN;
end

% ------------------------------------------------------------ main solve
[s, L, Rfit, tfit] = jointFit(C.P, C.Cenc, A, C.lineLen, opts);

% ------------------------------------ optional anchor-shape refinement
if opts.refineAnchors
    th0 = [A(2,2), -A(3,2), -A(1,1)];          % [Ld/2, Ld/2, sqrt(3)/2*Ld]
    obj = @(th) triResidual(th, C.P, C.Cenc, C.lineLen, opts);
    th  = fminsearch(obj, th0, optimset('TolX', 1e-4, 'TolFun', 1e-7, ...
                        'MaxFunEvals', 400, 'Display', 'off'));
    A = [[-th(3), 0, 0]; [0, th(1), 0]; [0, -th(2), 0]];
    [s, L, Rfit, tfit] = jointFit(C.P, C.Cenc, A, C.lineLen, opts);
end

ppc = opts.ppcNominal * s;

% --------------------------------- residuals in the fitted (length) model
Qfit = (Rfit' * (C.P - repmat(tfit, N, 1))')';   % robot -> sensor frame
Dfit = distToAnchors(Qfit, A);
rFit = s * C.Cenc + repmat(L, N, 1);
res  = rFit - Dfit;

rmsLen = sqrt(mean(res(:).^2));
maxLen = max(abs(res(:)));

% ------------------------- position residuals with the position-space fit
q = trilat(A, rFit);
ok = all(isfinite(q), 2);
[R, t] = kabsch(q(ok,:), C.P(ok,:));
qRobot = (R * q')' + repmat(t, N, 1);
posErr = sqrt(sum((qRobot - C.P).^2, 2));
posErr(~ok) = NaN;

rmsPos = sqrt(mean(posErr(isfinite(posErr)).^2));
maxPos = max(posErr(isfinite(posErr)));

% ----------------------------------------------------- per-wire scaling
Cm = mean(C.Cenc, 1);
Dm = mean(Dfit, 1);
X  = C.Cenc - repmat(Cm, N, 1);
Y  = Dfit   - repmat(Dm, N, 1);
sWire = zeros(1,3);
for i = 1:3
    sWire(i) = sum(X(:,i).*Y(:,i)) / sum(X(:,i).^2);
end
spreadPct = (max(sWire) - min(sWire)) / mean(sWire) * 100;

% ------------------------------------------------------ cross validation
sLOO = nan(N,1);
for k = 1:N
    keep = true(N,1); keep(k) = false;
    sLOO(k) = fitSlope(C.Cenc(keep,:), Dfit(keep,:));
end
cvMean = mean(sLOO);
cvStd  = std(sLOO);
cvMax  = max(abs(sLOO - s));

% ------------------------------------------------------ pair diagnostics
pairs = nchoosek(1:N, 2);
ratioP = nan(size(pairs,1), 3);
for k = 1:size(pairs,1)
    dc = C.Cenc(pairs(k,1),:) - C.Cenc(pairs(k,2),:);
    dd = Dfit(pairs(k,1),:)    - Dfit(pairs(k,2),:);
    good = abs(dd) >= opts.minAbsDd;
    ratioP(k,good) = dc(good) ./ dd(good);
end

% ------------------------------------------------- vertical 600 mm stroke
[pairIdx, dz] = findVerticalStroke(C.P);
if isempty(pairIdx)
    strokeRatio = [NaN NaN NaN];
else
    dc = C.Cenc(pairIdx(1),:) - C.Cenc(pairIdx(2),:);
    dd = Dfit(pairIdx(1),:)   - Dfit(pairIdx(2),:);
    strokeRatio = dc ./ dd;
end

% ------------------------------------------------------------- verdict
if spreadPct > 0.05
    verdict = 'REJECT';
elseif abs(s - 1) * 100 < 0.1
    verdict = 'KEEP';
else
    verdict = 'UPDATE';
end

% -------------------------------------------------------------- output
out = struct();
out.file          = xmlFile;
out.N             = N;
out.s             = s;
out.ppcNominal    = opts.ppcNominal;
out.ppc           = ppc;
out.sPerWire      = sWire;
out.wireSpreadPct = spreadPct;
out.lineLenFitted = L;
out.lineLenRel    = L - mean(L);
out.lineLenXml    = C.lineLen;
out.fixedL        = opts.fixedL;
out.anchors       = A;
out.R             = R;
out.t             = t;
out.rmsLength     = rmsLen;
out.maxLength     = maxLen;
out.rmsPosition   = rmsPos;
out.maxPosition   = maxPos;
out.residuals     = res;
out.posErrors     = posErr;
out.sLOO          = sLOO;
out.cv            = struct('mean', cvMean, 'std', cvStd, 'maxDev', cvMax);
out.stroke        = struct('points', pairIdx, 'dz', dz, 'ratio', strokeRatio);
out.check         = struct('trilatVsSpragMax', chkMax, ...
                           'trilatVsSpragMean', chkMean);
out.verdict       = verdict;
out.opts          = opts;

% -------------------------------------------------------------- report
if opts.verbose
    fprintf('\n=== PULLEY_PER_CODE 标定 ===\n');
    fprintf('文件             : %s\n', xmlFile);
    fprintf('标定点数         : %d\n', N);
    fprintf('初始 PPC         : %.7f\n', opts.ppcNominal);
    fprintf('\n比例 s           : %.6f  (%+.3f %%)\n', s, (s-1)*100);
    fprintf('  单根线比例     : %.6f  %.6f  %.6f\n', sWire);
    fprintf('  线间离散度     : %.4f %%\n', spreadPct);
    fprintf('建议 PPC         : %.7f\n', ppc);

    fprintf('\n外部线长（仅供参考）\n');
    if isempty(opts.fixedL)
        fprintf('  拟合 L         : %.2f  %.2f  %.2f mm\n', L);
        fprintf('  相对 dL        : %+.2f  %+.2f  %+.2f mm\n', L - mean(L));
    else
        fprintf('  固定 L         : %.2f  %.2f  %.2f mm\n', L);
        fprintf('  相对 dL        : %+.2f  %+.2f  %+.2f mm\n', L - mean(L));
    end
    fprintf('  XML line_len   : %.2f  %.2f  %.2f mm\n', C.lineLen);
    fprintf('  相对 dL        : %+.2f  %+.2f  %+.2f mm\n', C.lineLen - mean(C.lineLen));
    fprintf('  （只有相对 dL 可辨识；公共分量与锚点几何耦合，\n');
    fprintf('    用 fixedL 对实测的三根外部线长打分。）\n');

    fprintf('\n长度残差（拟合目标）\n');
    fprintf('  RMS            : %.3f mm\n', rmsLen);
    fprintf('  最大           : %.3f mm\n', maxLen);
    fprintf('位置残差（名义锚点、刚性手眼）\n');
    fprintf('  RMS            : %.2f mm\n', rmsPos);
    fprintf('  最大           : %.2f mm\n', maxPos);

    fprintf('\n留一点交叉验证\n');
    fprintf('  s 均值 / 标准差: %.6f / %.6f\n', cvMean, cvStd);
    fprintf('  最大 |s - s0|  : %.6f  (%.4f %%)\n', cvMax, cvMax/s*100);

    if ~isempty(pairIdx)
        fprintf('\n竖直行程         : 点 %d -> %d，%.1f mm\n', ...
                C.ids(pairIdx(1)), C.ids(pairIdx(2)), dz);
        fprintf('  dLen / dGeo    : %.6f  %.6f  %.6f\n', strokeRatio);
    end

    fprintf('\n自检\n');
    fprintf('  trilat(pos_len+line_len)  vs XML sprag_point : 最大 %.3f mm\n', chkMax);
    if isfield(C, 'R0')
        ang = acosd(min(1, max(-1, (trace(R' * C.R0) - 1) / 2)));
        fprintf('  手眼 vs XML matrix1                          : %.3f deg\n', ang);
    end

    fprintf('\n结论             : %s\n', verdictCn(verdict));
    if strcmp(verdict, 'UPDATE')
        fprintf('  把 %.7f 写入 PULLEY_PER_CODE，然后冻结。\n', ppc);
    elseif strcmp(verdict, 'REJECT')
        fprintf('  各线比例不一致：检查拉线/外部线长传感器，而不是 PPC。\n');
    end
    fprintf('\n');
end

% ---------------------------------------------------------------- plots
if opts.plot
    figure('Name', 'PULLEY_PER_CODE 标定', 'Color', 'w');

    subplot(2,1,1);
    stem(1:N, posErr, 'filled'); grid on;
    xlabel('标定点'); ylabel('位置残差 [mm]');
    title(sprintf('s = %.6f，建议 PPC = %.7f', s, ppc));

    subplot(2,1,2); hold on; grid on;
    cols = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
    for i = 1:3
        idx = isfinite(ratioP(:,i));
        xv  = abs(Dfit(pairs(idx,1),i) - Dfit(pairs(idx,2),i));
        plot(xv, ratioP(idx,i), 'o', 'Color', cols(i,:), 'MarkerSize', 4);
    end
    plot(xlim, [s s], 'k--', 'LineWidth', 1.2);
    xlabel('|距离变化量| [mm]'); ylabel('dLen / dGeo');
    title('两点间比例（虚线为全局 s）');
    legend({'线 1','线 2','线 3'}, 'Location', 'best');
end
end


% =====================================================================
%                              local functions
% =====================================================================

function o = fillOpts(o)
def = struct('ppcNominal', 0.0492480, 'refineAnchors', false, ...
             'plot', true, 'verbose', true, 'maxIter', 200, ...
             'minAbsDd', 200, 'fixedL', []);
f = fieldnames(def);
for i = 1:numel(f)
    if ~isfield(o, f{i}), o.(f{i}) = def.(f{i}); end
end
end

% ---------------------------------------------------------------------
function C = parseXml(xmlFile)
doc = xmlread(xmlFile);

C.sensorDis = getScalar(doc, 'sensor_dis');
C.lineLen   = [getScalar(doc,'line_len_1'); ...
               getScalar(doc,'line_len_2'); ...
               getScalar(doc,'line_len_3')]';

pc = doc.getElementsByTagName('position_calibration');
if pc.getLength() == 0
    error('calibrate_ppc:noCalib', ...
          '%s 中没有 <position_calibration> 节点。', xmlFile);
end
pc = pc.item(0);

P = []; Cenc = []; SP = []; ids = [];
for i = 1:32
    el = pc.getElementsByTagName(sprintf('point%d', i));
    if el.getLength() == 0, continue; end
    v = nums(el.item(0).getTextContent());
    if numel(v) < 3, continue; end

    el2 = pc.getElementsByTagName(sprintf('position_len%d', i));
    if el2.getLength() == 0
        error('calibrate_ppc:missingLen', ...
              '第 %d 个点缺少 <position_len%d>。', i, i);
    end
    w = nums(el2.item(0).getTextContent());
    if numel(w) ~= 3
        error('calibrate_ppc:badLen', ...
              '<position_len%d> 不是 3 个数。', i);
    end

    P(end+1,:)    = v(1:3);      %#ok<AGROW>
    Cenc(end+1,:) = w(:)';       %#ok<AGROW>
    ids(end+1,1)  = i;           %#ok<AGROW>

    el3 = pc.getElementsByTagName(sprintf('sprag_point%d', i));
    if el3.getLength() > 0
        u = nums(el3.item(0).getTextContent());
        if numel(u) >= 3
            SP(end+1,:) = u(1:3); %#ok<AGROW>
        else
            SP(end+1,:) = [NaN NaN NaN]; %#ok<AGROW>
        end
    else
        SP(end+1,:) = [NaN NaN NaN]; %#ok<AGROW>
    end
end

C.P     = P;
C.Cenc  = Cenc;
C.sprag = SP;
C.ids   = ids;

% optional hand-eye from the XML, used only for a diagnostics comparison
el = doc.getElementsByTagName('matrix1');
if el.getLength() > 0
    v = nums(el.item(0).getTextContent());
    if numel(v) == 16
        M = reshape(v, 4, 4)';       % XML stores row-major
        C.R0 = M(1:3,1:3);
        C.t0 = M(1:3,4)';
    end
end
end

% ---------------------------------------------------------------------
function v = getScalar(doc, tag)
el = doc.getElementsByTagName(tag);
if el.getLength() == 0
    error('calibrate_ppc:missingTag', 'XML 中缺少 <%s>。', tag);
end
v = nums(el.item(0).getTextContent());
if isempty(v)
    error('calibrate_ppc:emptyTag', '<%s> 为空。', tag);
end
v = v(1);
end

% ---------------------------------------------------------------------
function v = nums(txt)
s = char(txt);
s = strrep(s, ',', ' ');
s = strrep(s, sprintf('\r'), ' ');
s = strrep(s, sprintf('\n'), ' ');
v = sscanf(s, '%f');
v = v(:);
end

% ---------------------------------------------------------------------
function A = anchorsNominal(Ld)
% Firmware convention: A on -x, B on +y, C on -y, sensor_dis = Ld.
A = [-sqrt(3)/2*Ld,  0,      0;
      0,              Ld/2,  0;
      0,             -Ld/2,  0];
end

% ---------------------------------------------------------------------
function q = trilat(A, r)
% Same construction and z-branch as Position_Calc() in the firmware.
a1 = A(1,:); a2 = A(2,:); a3 = A(3,:);
ex = a2 - a1;
dd = norm(ex);
ux = ex / dd;

v   = a3 - a1;
ii  = dot(ux, v);
eyv = v - ii * ux;
jj  = norm(eyv);
uy  = eyv / jj;
uz  = cross(ux, uy);

N = size(r,1);
q = nan(N,3);
for n = 1:N
    r1 = r(n,1); r2 = r(n,2); r3 = r(n,3);
    x = (r1^2 - r2^2 + dd^2) / (2*dd);
    y = (r1^2 - r3^2 + ii^2 + jj^2) / (2*jj) - (ii/jj) * x;
    z2 = r1^2 - x^2 - y^2;
    if z2 < 0, continue; end
    q(n,:) = a1 + x*ux + y*uy - sqrt(z2)*uz;
end
end

% ---------------------------------------------------------------------
function D = distToAnchors(Q, A)
N = size(Q,1);
D = zeros(N,3);
for i = 1:3
    d = Q - repmat(A(i,:), N, 1);
    D(:,i) = sqrt(sum(d.^2, 2));
end
end

% ---------------------------------------------------------------------
function [R, t] = kabsch(Q, P)
% rigid p = R*q + t, Q and P both N x 3, proper rotation, no scale
N = size(Q,1);
cq = mean(Q,1);
cp = mean(P,1);
X = Q - repmat(cq, N, 1);
Y = P - repmat(cp, N, 1);
H = X' * Y;
[U, ~, V] = svd(H);
d = sign(det(V * U'));
if d == 0, d = 1; end
R = V * diag([1 1 d]) * U';
t = cp - (R * cq')';
end

% ---------------------------------------------------------------------
function R = rotvec2mat(w)
w = w(:)';
th = norm(w);
if th < 1e-12
    R = eye(3);
    return;
end
k = w / th;
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
R = eye(3) + sin(th)*K + (1-cos(th))*(K*K);
end

% ---------------------------------------------------------------------
function w = rotmat2vec(R)
th = acos(max(-1, min(1, (trace(R)-1)/2)));
if th < 1e-12
    w = [0 0 0];
    return;
end
k = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)] / (2*sin(th));
w = (k * th)';
end

% ---------------------------------------------------------------------
function f = residFun(x, P, Cenc, A, Lfix)
% x = [w(3) t(3) s L(3)], f is the vector of length residuals
% When Lfix is non-empty the L block of x is absent and Lfix is used.
R  = rotvec2mat(x(1:3));
tv = x(4:6);
s  = x(7);
if isempty(Lfix)
    Lv = x(8:10);
else
    Lv = Lfix(:)';
end

N  = size(P,1);
Q  = (R' * (P - repmat(tv, N, 1))')';     % robot -> sensor frame
D  = distToAnchors(Q, A);
f  = s*Cenc + repmat(Lv, N, 1) - D;
f  = f(:);
end

% ---------------------------------------------------------------------
function [s, L, R, t] = jointFit(P, Cenc, A, L0, opts)
% Levenberg-Marquardt on [w t s L], minimising the length residual.
% If opts.fixedL is set, L is held at that triple and only [w t s] move.
N = size(P,1);
Lfix = opts.fixedL;
if ~isempty(Lfix)
    Lfix = Lfix(:)';
    if numel(Lfix) ~= 3
        error('calibrate_ppc:badFixedL', ...
              'opts.fixedL 必须是 3 个值，实际给了 %d 个。', numel(Lfix));
    end
    L0 = Lfix;                       % also used for the initialisation
end

q0 = trilat(A, Cenc + repmat(L0(:)', N, 1));
ok = all(isfinite(q0), 2);
if sum(ok) < 6
    error('calibrate_ppc:trilatFail', ...
          '太多点三边定位失败。');
end
[R0, t0] = kabsch(q0(ok,:), P(ok,:));
w0 = rotmat2vec(R0);

if isempty(Lfix)
    x = [w0(:)', t0(:)', 1, L0(:)'];
    M = 10;
else
    x = [w0(:)', t0(:)', 1];
    M = 7;
end
f    = residFun(x, P, Cenc, A, Lfix);
cost = sum(f.^2);
lam  = 1e-3;

for it = 1:opts.maxIter
    J = zeros(numel(f), M);
    for j = 1:M
        h  = 1e-6;
        xp = x; xp(j) = xp(j) + h;
        xm = x; xm(j) = xm(j) - h;
        J(:,j) = (residFun(xp,P,Cenc,A,Lfix) - residFun(xm,P,Cenc,A,Lfix)) / (2*h);
    end

    g = J' * f;
    H = J' * J;

    improved = false;
    dx = zeros(1,M);
    for tries = 1:14
        Aq = H + lam*diag(diag(H)) + 1e-12*eye(M);
        dx = -(Aq \ g);
        dx = dx(:)';
        xn = x + dx;
        fn = residFun(xn, P, Cenc, A, Lfix);
        cn = sum(fn.^2);
        if cn < cost
            x = xn;
            f = fn;
            cost = cn;
            lam = max(lam/3, 1e-12);
            improved = true;
            break;
        end
        lam = lam * 8;
    end
    if ~improved, break; end
    if norm(dx) < 1e-12, break; end
end

R = rotvec2mat(x(1:3));
t = x(4:6);
s = x(7);
if isempty(Lfix)
    L = x(8:10);
else
    L = Lfix;
end
end

% ---------------------------------------------------------------------
function s = fitSlope(c, D)
% closed-form LS for s*c + L = D  with L eliminated (per-wire or global)
n  = size(c,1);
cm = mean(c,1);
dm = mean(D,1);
X  = c - repmat(cm, n, 1);
Y  = D - repmat(dm, n, 1);
s  = sum(sum(X .* Y)) / sum(sum(X .* X));
end

% ---------------------------------------------------------------------
function e = triResidual(th, P, Cenc, L0, opts)
% objective for the optional anchor-shape refinement
if any(th(:) <= 1) || any(~isfinite(th))
    e = 1e6;
    return;
end
A = [[-th(3), 0, 0]; [0, th(1), 0]; [0, -th(2), 0]];
try
    [s, L, R, t] = jointFit(P, Cenc, A, L0, opts);
catch
    e = 1e6;
    return;
end
if ~isfinite(s)
    e = 1e6;
    return;
end
N  = size(P,1);
Q  = (R' * (P - repmat(t, N, 1))')';
D  = distToAnchors(Q, A);
res = s*Cenc + repmat(L, N, 1) - D;
e  = sqrt(mean(res(:).^2));
end

% ---------------------------------------------------------------------
function s = verdictCn(v)
% Chinese label for the verdict string.  The value stored in out.verdict
% stays English ('KEEP' / 'UPDATE' / 'REJECT') because it is compared as a
% string elsewhere; only the printed form is translated.
switch v
    case 'KEEP',   s = '保持（KEEP）';
    case 'UPDATE', s = '更新（UPDATE）';
    case 'REJECT', s = '拒绝（REJECT）';
    otherwise,     s = v;
end
end

% ---------------------------------------------------------------------
function [pairIdx, dz] = findVerticalStroke(P)
% pair of points with the same x,y and the largest z separation
N = size(P,1);
best = 0;
pairIdx = [];
dz = NaN;
for j = 1:N
    for k = j+1:N
        if norm(P(j,1:2) - P(k,1:2)) < 1e-3
            d = abs(P(j,3) - P(k,3));
            if d > best
                best = d;
                pairIdx = [j k];
                dz = d;
            end
        end
    end
end
end
