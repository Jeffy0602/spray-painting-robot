function out = calibrate_anchors(xmlFile, opts)
%CALIBRATE_ANCHORS  锚点三角形坐标与PPC的出厂校准.
%
%   out = calibrate_anchors(xmlFile)
%   out = calibrate_anchors(xmlFile, opts)
%
% 读取标定后的xml文件，对锚点三角形状、拉线传感器比例系数以及标定矩阵进行联合拟合
% 并返回可烧录至固件的参数值
% 该函数设计用于出厂时，每台设备仅需做一次校准标定
% 使用用法与calibrate_ppc.m用于求解PPC场景一致
%
% 数学模型 (参考 Position_Calc()):
%   A1 = (-dx, 0, 0)      A2 = (0, +dy, 0)      A3 = (0, -dz, 0)
%   r_i = s * c_i + L_i
%  dx = sqrt(3)/2 * sensor_dis, dy = dz = sensor_dis/2.
%
% OPTIONS (opts.<field>)
%   opts.ppcNominal    生成该XML中<position_len>时固件所用的数值 [0.0492480]
%   opts.fixedL        三根外部线的实际长度 [L1 L2 L3]，单位 mm。
%                      三根可以互不相同（非标件人工装配，相差十几mm很正常）。
%                      [] = 取 XML 中 <line_len_N> 存储的值。      [ [] ]
%   opts.fitRelativeL  true  : 固定三根的平均值，两个相对偏移参与拟合
%                      false : 三根全部按 fixedL 固定，只拟合锚点/PPC/手眼
%                      外部线为装配工实测的实物长度时用 false。    [false]
%   opts.anchor0       已烧进固件的锚点参数 [dx dy dz]，单位 mm。
%                      用作初值和 <sprag_pointN> 自检的基准。
%                      新机器（固件还是名义锚点）留空。            [ [] ]
%   opts.plot          是否画图。                                   [true]
%   opts.verbose       是否打印报告。                               [true]
%   opts.maxIter       Levenberg-Marquardt 迭代上限。               [300]
%
% 关于外部线长（重要）
%   三根 L 是逐根进入模型的：r_i = s*c_i + L_i。模型从不假设三根等长，
%   相差 10~20 mm 也能准确表达，前提是输入值与实物一致。
%   但三根的"公共值"本身不可辨识：三根同时加 δ，近似等价于把锚点三角形
%   缩放一下，标定点分不开这两者（实测扫描 L=384~444 时 posRMS 底部在
%   414~419，平坦区约 ±10 mm）。所以必须锁住一个方向：
%     fitRelativeL=false —— 用实测长度锁死三根，只解锚点，物理意义最清楚；
%     fitRelativeL=true  —— 只锁平均值，让数据吸收相对误差。注意相对量与
%                           锚点形状近似退化（锚点 y 向 1 mm ≈ 线长 0.14 mm），
%                           拟合出的相对值会带着这份不确定性。
%   无论哪种模式，都必须保证"标定用的 L"与"烧进 FPGA 的 L"完全一致。
%
% OUTPUT
%   .ppc         推荐的 PULLEY_PER_CODE（每编码脉冲对应滑轮行程）
%   .s            缩放系数, PPC_true / ppcNominal
%   .lineLen      待烧录的三个长度 L（根据 fitRelativeL 参数，可为完全固定值，或固定均值加拟合相对分量）
%   .lineLenRel   L - mean(L)
%   .lineLenMeasured  从XML读取到的长度L
%   .lineLenDiag  无相对量拟合得到的诊断长度 L（fitRelativeL 为 true 时，等同于.lineLen）
%   .dLDiag       诊断长度 lineLenDiag - 实测长度lineLenMeasured
%   .anchorParams [dx dy dz] 单位 mm
%   .anchors      3x3 锚点坐标
%   .anchorsNominal 3x3 标称三角形锚点
%   .anchorCurrent 固件当前使用的 [dx dy dz]（opts.anchor0）
%   .sides        拟合得到的边长 A1A2、A1A3、A2A3
%   .sidesNominal 初始边长
%   .sidesCurrent side lengths of opts.anchor0
%   .R .t         hand-eye, p_robot = R * q_sensor + t
%   .matrix1      4x4 in the xml layout (row-major, 16 numbers)
%   .rmsLength .maxLength .rmsPosition .maxPosition
%   .check.trilatVsSpragMax
%   .verdict      'KEEP' | 'UPDATE' | 'REJECT'
%
% No toolbox is required.

% ---------------------------------------------------------------- inputs
if nargin < 1 || isempty(xmlFile)
    d = dir('*.xml');
    if isempty(d)
        error('calibrate_anchors:noFile', ...
              '未指定 XML 文件，当前文件夹内也没有找到。');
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
    error('calibrate_anchors:tooFewPoints', ...
          '至少需要 6 个标定点，实际只有 %d 个。', N);
end

Ld = C.sensorDis;
Anom = anchorsNominal(Ld);

% anchors currently burned in the firmware (starting point + self check)
if isempty(opts.anchor0)
    A0 = Anom;
else
    a0 = opts.anchor0(:)';
    if numel(a0) ~= 3
        error('calibrate_anchors:badAnchor0', ...
              'opts.anchor0 必须是 3 个值，实际给了 %d 个。', numel(a0));
    end
    A0 = [-a0(1) 0 0; 0 a0(2) 0; 0 -a0(3) 0];
end

if isempty(opts.fixedL)
    L0 = C.lineLen;
else
    L0 = opts.fixedL;
    if numel(L0) ~= 3
        error('calibrate_anchors:badFixedL', ...
              'opts.fixedL 必须是 3 个值，实际给了 %d 个。', numel(L0));
    end
    L0 = L0(:)';
end
Lc = mean(L0);

% ------------------------------------------------------------------ fit
[s, L, R, t, A, nIter] = fitAnchors(C.P, C.Cenc, L0, A0, ...
                                    opts.fitRelativeL, opts.maxIter);

ppc = opts.ppcNominal * s;
dL  = L - mean(L);

% 三根 L 已固定时，再放开相对值解一次，仅作参考：
% 看"数据建议的逐根长度"与实测值差多少，用来发现量错的那一根。
Ldiag = L;
if ~opts.fitRelativeL
    [~, Ldiag] = fitAnchors(C.P, C.Cenc, L0, A0, true, opts.maxIter);
end
dDiag = Ldiag - L0(:)';

% ------------------------------------------------------------ residuals
Npt = size(C.P, 1);
Qfit = (R' * (C.P - repmat(t, Npt, 1))')';   % robot -> sensor frame
Dfit = distToAnchors(Qfit, A);
rFit = s * C.Cenc + repmat(L, Npt, 1);
res  = rFit - Dfit;

rmsLen = sqrt(mean(res(:).^2));
maxLen = max(abs(res(:)));

q = trilat(A, rFit);
ok = all(isfinite(q), 2);
if sum(ok) < 6
    error('calibrate_anchors:trilatFail', '太多点三边定位失败。');
end
[R2, t2] = kabsch(q(ok,:), C.P(ok,:));
qRobot = (R2 * q')' + repmat(t2, Npt, 1);
posErr = sqrt(sum((qRobot - C.P).^2, 2));
posErr(~ok) = NaN;

rmsPos = sqrt(mean(posErr(isfinite(posErr)).^2));
maxPos = max(posErr(isfinite(posErr)));

% sanity: XML sprag_point
% The XML stores the firmware trilateration result (sprag_pointN); rebuild
% it from position_len + line_len with the anchors CURRENTLY in the firmware
% (opts.anchor0).  This proves that the parser, the trilateration and the
% anchor convention match; after a firmware update pass the new values here.
qChk  = trilat(A0, C.Cenc + repmat(C.lineLen, N, 1));
okChk = all(isfinite(qChk), 2) & all(isfinite(C.sprag), 2);
if any(okChk)
    eChk   = sqrt(sum((qChk(okChk,:) - C.sprag(okChk,:)).^2, 2));
    chkMax = max(eChk);
else
    chkMax = NaN;
end

% --------------------------------------------------------- anchor report
sides   = [norm(A(1,:) - A(2,:)); norm(A(1,:) - A(3,:)); norm(A(2,:) - A(3,:))];
sidesN  = [norm(Anom(1,:) - Anom(2,:)); norm(Anom(1,:) - Anom(3,:)); ...
           norm(Anom(2,:) - Anom(3,:))];
sidesC  = [norm(A0(1,:) - A0(2,:)); norm(A0(1,:) - A0(3,:)); ...
           norm(A0(2,:) - A0(3,:))];
dSide   = sides - sidesC;
anchorParams = [-A(1,1), A(2,2), -A(3,2)];
anchorNom    = [-Anom(1,1), Anom(2,2), -Anom(3,2)];
anchorCur    = [-A0(1,1), A0(2,2), -A0(3,2)];

% ------------------------------------------------------------- verdict
if max(abs(dSide)) < 0.2
    verdict = 'KEEP';
elseif max(abs(dSide)) < 2.0
    verdict = 'UPDATE';
else
    verdict = 'REJECT';
end

% -------------------------------------------------------------- output
out = struct();
out.file           = xmlFile;
out.N              = N;
out.s              = s;
out.ppcNominal     = opts.ppcNominal;
out.ppc            = ppc;
out.lineLen        = L;
out.lineLenRel     = dL;
out.lineLenMeasured = L0;
out.lineLenDiag    = Ldiag;
out.dLDiag         = dDiag;
out.fixedL         = opts.fixedL;
out.anchorParams   = anchorParams;
out.anchors        = A;
out.anchorsNominal = Anom;
out.anchorNominal  = anchorNom;
out.anchorCurrent  = anchorCur;
out.sides          = sides;
out.sidesNominal   = sidesN;
out.sidesCurrent   = sidesC;
out.R              = R2;
out.t              = t2;
out.matrix1        = [R2, t2(:); 0 0 0 1];
out.rmsLength      = rmsLen;
out.maxLength      = maxLen;
out.rmsPosition    = rmsPos;
out.maxPosition    = maxPos;
out.residuals      = res;
out.posErrors      = posErr;
out.check          = struct('trilatVsSpragMax', chkMax);
out.verdict        = verdict;
out.iterations     = nIter;
out.opts           = opts;

% -------------------------------------------------------------- report
if opts.verbose
    fprintf('\n=== 锚点几何标定 ===\n');
    fprintf('文件             : %s\n', xmlFile);
    fprintf('标定点数         : %d\n', N);
    fprintf('名义 PPC         : %.7f\n', opts.ppcNominal);
    fprintf('名义 sensor_dis  : %.2f mm\n', Ld);

    if opts.fitRelativeL
        fprintf('\n外部线长（三根公共值固定 = %.2f，相对偏移参与拟合）\n', Lc);
    else
        fprintf('\n外部线长（三根全部按输入值固定，不参与拟合）\n');
    end
    if isempty(opts.fixedL)
        fprintf('  输入（取自 XML line_len）: %.2f  %.2f  %.2f mm\n', C.lineLen);
    else
        fprintf('  输入（fixedL）          : %.2f  %.2f  %.2f mm\n', L0);
    end
    fprintf('  采用（与锚点一起烧录）  : %.2f  %.2f  %.2f mm\n', L);
    fprintf('  相对 dL                 : %+.2f  %+.2f  %+.2f mm\n', dL);

    fprintf('\n  逐根对比（用于发现量错的那一根）\n');
    fprintf('                  L1        L2        L3\n');
    fprintf('    实测/设定  %8.2f  %8.2f  %8.2f mm\n', L0);
    fprintf('    数据建议   %8.2f  %8.2f  %8.2f mm\n', Ldiag);
    fprintf('    差值       %+8.2f  %+8.2f  %+8.2f mm\n', dDiag);
    fprintf('    判定       ');
    for j = 1:3
        if abs(dDiag(j)) < 1.5
            tag = '正常';
        elseif abs(dDiag(j)) < 3.0
            tag = '注意';
        else
            tag = '复测';
        end
        fprintf('  %s    ', tag);
    end
    fprintf('\n');
    if opts.fitRelativeL
        fprintf('  说明：采用值即数据建议值；某根差值偏大时，先核对该根的实测长度。\n');
    else
        fprintf('  说明：建议值带着锚点形状的近似退化方向，仅用于诊断；\n');
        fprintf('        差值超过 3 mm 的那根建议重新测量，不要直接照抄建议值。\n');
    end

    fprintf('\n锚点参数 (mm)\n');
    fprintf('  名义           : dx %8.3f  dy %8.3f  dz %8.3f\n', anchorNom);
    fprintf('  当前（固件）   : dx %8.3f  dy %8.3f  dz %8.3f\n', anchorCur);
    fprintf('  拟合           : dx %8.3f  dy %8.3f  dz %8.3f\n', anchorParams);
    fprintf('  修正（相对当前）:   %+8.3f     %+8.3f     %+8.3f\n', ...
            anchorParams - anchorCur);

    fprintf('\n锚点三角形边长 (mm)\n');
    fprintf('  名义           : %.3f  %.3f  %.3f\n', sidesN);
    fprintf('  当前（固件）   : %.3f  %.3f  %.3f\n', sidesC);
    fprintf('  拟合           : %.3f  %.3f  %.3f\n', sides);
    fprintf('  偏差（相对当前）: %+.3f  %+.3f  %+.3f\n', dSide);

    fprintf('\nPULLEY_PER_CODE\n');
    fprintf('  s              : %.6f  (%+.3f %%)\n', s, (s-1)*100);
    fprintf('  建议 PPC       : %.7f\n', ppc);

    fprintf('\n残差\n');
    fprintf('  长度 RMS / 最大: %.3f / %.3f mm\n', rmsLen, maxLen);
    fprintf('  位置 RMS / 最大: %.2f / %.2f mm\n', rmsPos, maxPos);

    if isfinite(chkMax)
        fprintf('\n自检\n');
        fprintf('  trilat(pos_len+line_len) vs XML sprag_point : 最大 %.3f mm\n', chkMax);
        if isfield(C, 'R0')
            ang = acosd(min(1, max(-1, (trace(R2' * C.R0) - 1) / 2)));
            fprintf('  手眼 vs XML matrix1                         : %.3f deg\n', ang);
        end
    end

    fprintf('\n结论             : %s\n', verdictCn(verdict));
    if strcmp(verdict, 'UPDATE')
        fprintf('  把下面的锚点参数和 PPC 写入固件；外部线长若与 FPGA 当前值不同，一并写入。\n');
        fprintf('  然后重新录一组标定点确认。\n');
    elseif strcmp(verdict, 'REJECT')
        fprintf('  修正量过大：先检查传感器安装、sensor_dis 和三根线的实际走向。\n');
    end

    fprintf('\n--- 烧录值 ---\n');
    fprintf('#define ANCHOR_DX   %.4f\n', anchorParams(1));
    fprintf('#define ANCHOR_DY   %.4f\n', anchorParams(2));
    fprintf('#define ANCHOR_DZ   %.4f\n', anchorParams(3));
    fprintf('#define PULLEY_PER_CODE  %.7f\n', ppc);
    fprintf('外部线长 L = %.2f, %.2f, %.2f mm\n', L);
    fprintf('matrix1 (行优先):\n');
    fprintf('  %.6f, %.6f, %.6f, %.6f,\n', out.matrix1(1,:));
    fprintf('  %.6f, %.6f, %.6f, %.6f,\n', out.matrix1(2,:));
    fprintf('  %.6f, %.6f, %.6f, %.6f,\n', out.matrix1(3,:));
    fprintf('  %.6f, %.6f, %.6f, %.6f\n',   out.matrix1(4,:));
    fprintf('\n定位公式（替换 Position_Calc 中的对应行）:\n');
    fprintf('  y = (r3*r3 - r2*r2 - ANCHOR_DZ*ANCHOR_DZ + ANCHOR_DY*ANCHOR_DY)\n');
    fprintf('      / (2.0 * (ANCHOR_DY + ANCHOR_DZ));\n');
    fprintf('  x = (r1*r1 - r2*r2 - ANCHOR_DX*ANCHOR_DX + ANCHOR_DY*ANCHOR_DY\n');
    fprintf('       - 2.0*y*ANCHOR_DY) / (2.0*ANCHOR_DX);\n');
    fprintf('  z = sqrt(r2*r2 - x*x - (y-ANCHOR_DY)*(y-ANCHOR_DY));\n');
    fprintf('\n注意：L 与锚点尺寸是耦合的，必须成套使用；改其中任何一个都要重标。\n');
    fprintf('\n');
end

% --------------------------------------------------------------- plots
if opts.plot
    figure('Name', '锚点几何标定', 'Color', 'w');

    subplot(2,1,1); hold on; grid on;
    plot([Anom(1,1) Anom(2,1) Anom(3,1) Anom(1,1)], ...
         [Anom(1,2) Anom(2,2) Anom(3,2) Anom(1,2)], 'k--o', 'LineWidth', 1.0);
    plot([A0(1,1) A0(2,1) A0(3,1) A0(1,1)], ...
         [A0(1,2) A0(2,2) A0(3,2) A0(1,2)], 'g:o', 'LineWidth', 1.2);
    plot([A(1,1) A(2,1) A(3,1) A(1,1)], ...
         [A(1,2) A(2,2) A(3,2) A(1,2)], 'b-o', 'LineWidth', 1.5);
    legend({'名义', '当前（固件）', '拟合'}, 'Location', 'best');
    axis equal; xlabel('x [mm]'); ylabel('y [mm]');
    title(sprintf('锚点三角形（dx=%.2f dy=%.2f dz=%.2f）', anchorParams));
    text(A(1,1), A(1,2), '  A1', 'VerticalAlignment', 'bottom');
    text(A(2,1), A(2,2), '  A2', 'VerticalAlignment', 'bottom');
    text(A(3,1), A(3,2), '  A3', 'VerticalAlignment', 'top');

    subplot(2,1,2);
    stem(1:N, posErr, 'filled'); grid on;
    xlabel('标定点'); ylabel('位置残差 [mm]');
    title(sprintf('位置残差 RMS = %.2f mm，PPC = %.7f', rmsPos, ppc));
end
end

% =====================================================================
%                              local functions
% =====================================================================

function o = fillOpts(o)
def = struct('ppcNominal', 0.0492480, 'fixedL', [], 'fitRelativeL', false, ...
             'anchor0', [], 'plot', true, 'verbose', true, 'maxIter', 300);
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
    error('calibrate_anchors:noCalib', ...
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
        error('calibrate_anchors:missingLen', ...
              '第 %d 个点缺少 <position_len%d>。', i, i);
    end
    w = nums(el2.item(0).getTextContent());
    if numel(w) ~= 3
        error('calibrate_anchors:badLen', ...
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

el = doc.getElementsByTagName('matrix1');
if el.getLength() > 0
    v = nums(el.item(0).getTextContent());
    if numel(v) == 16
        M = reshape(v, 4, 4)';
        C.R0 = M(1:3,1:3);
        C.t0 = M(1:3,4)';
    end
end
end

% ---------------------------------------------------------------------
function v = getScalar(doc, tag)
el = doc.getElementsByTagName(tag);
if el.getLength() == 0
    error('calibrate_anchors:missingTag', 'XML 中缺少 <%s>。', tag);
end
v = nums(el.item(0).getTextContent());
if isempty(v)
    error('calibrate_anchors:emptyTag', '<%s> 为空。', tag);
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
function f = residFun(x, P, Cenc, L0, fitRel)
% x = [w(3) t(3) s dL(2) dx dy dz]   (dL block present only if fitRel)
R  = rotvec2mat(x(1:3));
tv = x(4:6);
s  = x(7);
if fitRel
    Lv = mean(L0) + [x(8), x(9), -x(8)-x(9)];
    k  = 10;
else
    Lv = L0(:)';          % 三根各自的实测值，不能压成同一个数
    k  = 8;
end
dx = x(k); dy = x(k+1); dz = x(k+2);
A  = [-dx 0 0; 0 dy 0; 0 -dz 0];

N  = size(P,1);
Q  = (R' * (P - repmat(tv, N, 1))')';
D  = distToAnchors(Q, A);
f  = s*Cenc + repmat(Lv, N, 1) - D;
f  = f(:);
end

% ---------------------------------------------------------------------
function [s, L, R, t, A, nIter] = fitAnchors(P, Cenc, L0, Anom, fitRel, maxIter)
% Levenberg-Marquardt on [w t s dL(2) dx dy dz], length residual.
% fitRel=true : mean of L0 fixed, relative part fitted.
% fitRel=false: all three L held at L0 (the measured values).
N  = size(P,1);
L0 = L0(:)';
Lc = mean(L0);

q0 = trilat(Anom, Cenc + repmat(L0(:)', N, 1));
if any(~isfinite(q0(:)))
    error('calibrate_anchors:initFail', ...
          '初始 L 无法三边定位：L 与传感器几何不匹配。');
end
[R0, t0] = kabsch(q0, P);
w0 = rotmat2vec(R0);
a0 = [-Anom(1,1), Anom(2,2), -Anom(3,2)];

if fitRel
    x = [w0(:)', t0(:)', 1, 0, 0, a0];
    M = 12;
else
    x = [w0(:)', t0(:)', 1, a0];
    M = 10;
end

f    = residFun(x, P, Cenc, L0, fitRel);
cost = sum(f.^2);
lam  = 1e-3;

nIter = 0;
for it = 1:maxIter
    nIter = it;
    J = zeros(numel(f), M);
    for j = 1:M
        h  = 1e-6;
        xp = x; xp(j) = xp(j) + h;
        xm = x; xm(j) = xm(j) - h;
        J(:,j) = (residFun(xp,P,Cenc,L0,fitRel) - ...
                  residFun(xm,P,Cenc,L0,fitRel)) / (2*h);
    end

    g = J' * f;
    H = J' * J;

    improved = false;
    for tries = 1:14
        Aq = H + lam*diag(diag(H)) + 1e-12*eye(M);
        dxv = -(Aq \ g);
        dxv = dxv(:)';
        xn = x + dxv;
        fn = residFun(xn, P, Cenc, L0, fitRel);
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
    if norm(dxv) < 1e-12, break; end
end

R = rotvec2mat(x(1:3));
t = x(4:6);
s = x(7);
if fitRel
    L = Lc + [x(8), x(9), -x(8)-x(9)];
    k = 10;
else
    L = L0;               % 三根各自的实测值
    k = 8;
end
A = [-x(k) 0 0; 0 x(k+1) 0; 0 -x(k+2) 0];
end

% ---------------------------------------------------------------------
function s = verdictCn(v)
switch v
    case 'KEEP',   s = '保持（KEEP）';
    case 'UPDATE', s = '更新（UPDATE）';
    case 'REJECT', s = '拒绝（REJECT）';
    otherwise,     s = v;
end
end
