function depth_heading(options)
% 定深定向 / 航路（LOS）外部控制示例，接入点 control-runtime-v1（MATLAB R2020b 起；下面 Name=Value 的写法要 R2021a，
% R2020b 写成 depth_heading('Port', 6100, 'DepthM', 5)）。
% 算法、参数、通道表与 python/depth_heading.py、csharp/DepthHeading 相同，原理见 docs/原理说明/外部控制示例原理.md。
%
%   depth_heading(Port=6100, DepthM=5, HeadingDeg=90)                         % 定深 5 m、航向 90°
%   depth_heading(Port=6100, DepthM=5, Waypoints=[0 0; 30 0; 30 30; 0 30])    % 航路模式（要位置：理想测量调试或装了位置估计）
%
% 缺省增益按 100 kg 的演示 AUV 调；平台在 vehicle.config 里给了质量时，增益和前进推力按 质量 / ReferenceMassKg 缩放，
% 各轴上限再按每公斤可用的力封顶（同 python/depth_heading.py；轻的艇如 18 kg 的 LAUV 用原增益会横滚翻倒）。ReferenceMassKg=0 关掉缩放。
%
% 每次运行写一份 JSONL 日志（LogFile，缺省 depth_heading-<时间>.jsonl），格式同 python/depth_heading.py；用
% python/check_control_log.py 核对定深、航向误差（步骤见 sdk/link/README.md 的“在 MATLAB 里验收”）。
%
% 端口、令牌等连接信息在桌面端这次运行的「连接信息」里；从别的机器接入时 Host 填平台所在机器的地址、Token 填令牌。
% 本仓库的持续集成没有 MATLAB：这份示例由人在 MATLAB 里验证，自动测试跑的是同一算法的 Python、C# 版本。
arguments
    options.Host (1,1) string = "127.0.0.1"
    options.Port (1,1) double = 6100
    options.Token (1,1) string = ""
    options.Name (1,1) string = "depth-heading-matlab"
    options.ExpectRun (1,1) string = ""
    options.DepthM (1,1) double = 5
    options.HeadingDeg (1,1) double = 0
    options.Waypoints (:,2) double = zeros(0, 2)       % 每行 [北 东]，单位 m
    options.SurgeN (1,1) double = 40
    options.LookaheadM (1,1) double = 8
    options.AcceptM (1,1) double = 3
    options.KpDepth (1,1) double = 80
    options.KiDepth (1,1) double = 4
    options.KdDepth (1,1) double = 120
    options.KpHeading (1,1) double = 40
    options.KiHeading (1,1) double = 0.5
    options.KdHeading (1,1) double = 30
    options.KpRoll (1,1) double = 20
    options.KdRoll (1,1) double = 8
    options.KpPitch (1,1) double = 150
    options.KiPitch (1,1) double = 5
    options.KdPitch (1,1) double = 80
    options.ReferenceMassKg (1,1) double = 100   % 上面这些增益对应的艇的质量；0 = 不按质量缩放
    options.LogFile (1,1) string = ""                  % 新文件；空 = 当前目录下 depth_heading-<时间>.jsonl
end
waypoints = options.Waypoints;
[table, tableSha] = channelTable(~isempty(waypoints));
logFile = options.LogFile;
if strlength(logFile) == 0, logFile = "depth_heading-" + string(datetime("now", "Format", "yyyyMMdd-HHmmss")) + ".jsonl"; end
if isfile(logFile), error("depth_heading:log", "日志文件已经有了，换一个名字：%s", logFile); end
[log, problem] = fopen(logFile, "w", "n", "UTF-8");
if log < 0, error("depth_heading:log", "日志文件打不开：%s（%s）", logFile, problem); end
closeLog = onCleanup(@() fclose(log));
link = LinkClient(options.Name, LinkClient.ControlPoint, "Host", options.Host, "Port", options.Port, "Token", options.Token, ...
                  "Capabilities", "actuation-receipt.v1");
cleanup = onCleanup(@() link.close());
fprintf("已接入，等待运行配置……\n");

setup = []; ctl = []; vehicle = []; pending = []; lastForce = zeros(1, 6); lastCommit = NaN; steps = 0;
revision = 0; command = NaN; adopted = NaN;               % 交给平台的参考：目标变了就是新的一版，平台拒收“版本没变、目标变了”的参考
while true
    [channel, period, body, ok] = link.receive();
    if ~ok, break; end
    switch channel
        case "vehicle.config"
            vehicle = body;                                % 质量、指令上限（握手后发一次）：控制器按质量缩放增益
        case "control.setup"
            if ~isempty(setup), continue; end              % 平台重发同一份配置
            if body.schemaVersion ~= 1 || (strlength(options.ExpectRun) > 0 && string(body.runId) ~= options.ExpectRun)
                error("depth_heading:run", "运行号或配置版本不匹配，请读取本次运行的连接信息。");
            end
            context = jsondecode(body.physicalContextJson);
            active = logical(context.activeAxes);
            if ~all(active(3:6)) || (~isempty(waypoints) && ~active(1))
                error("depth_heading:axes", "这艘艇的 Fz、Mx、My、Mz（航路模式还有 Fx）不能都出力，本示例用不了。");
            end
            setup = body; setup.quantities = context.controlQuantities;
            writeLog(log, "setup", struct("packet", body, "client", "matlab " + version));
            if link.has("control.lifecycle")
                link.publish("control.lifecycle", struct("runId", body.runId, "session", link.Welcome.session, ...
                    "commandId", char(java.util.UUID.randomUUID().toString()), "action", "ready"), 0);
            end
            fprintf("就绪：运行 %s，测量来源 %s\n", body.runId, string(context.observationSource));
        case "control.commit"
            if ~isempty(pending) && string(body.inputId) == string(pending.input.inputId)
                lastCommit = body.committedStep; pending = [];
                writeLog(log, "commit", body);
            end
        case "control.input"
            if isempty(setup), continue; end
            if isempty(ctl)                                % 第一条输入时建：vehicle.config 和 control.setup 都已到
                ctl = newController(options, setup, vehicle);
                writeLog(log, "gains", struct("massKg", ctl.massKg, "scale", ctl.scale, "limits", ctl.limits));
                fprintf("增益倍数 %.3g（质量 %g kg），各轴上限 %s\n", ctl.scale, ctl.massKg, mat2str(ctl.limits, 4));
            end
            if ~isempty(pending)
                if string(pending.input.inputId) == string(body.inputId)
                    link.publish("control.output", pending.output, period);   % 平台重发同一条输入：原样再交一次，不重复积分
                    continue;
                end
                pending = [];                                % 上一条的回执没等到但平台已经往前走了（实时节拍）
            end
            [ctl, force] = controllerStep(ctl, body);
            if isempty(force), force = lastForce; end       % 这一步没有有效读数：保持上一步出力
            lastForce = force;
            if ~isnan(adopted) && ctl.targetHeading ~= adopted
                revision = revision + 1; command = erase(char(java.util.UUID.randomUUID().toString()), '-');
            end
            adopted = ctl.targetHeading;
            output = makeOutput(body, force, ctl, options, table, tableSha, setup.quantities, revision, command);
            writeLog(log, "output", struct("sourceStep", body.sourceStep, "measured", reshape(body.measured, 1, []), "force", force, ...
                "state", ctl.state, "targetHeading", ctl.targetHeading));
            pending = struct("input", body, "output", output);
            link.publish("control.output", output, period);
            steps = steps + 1;
            if mod(steps, 500) == 0
                fprintf("步 %d：深度 %.3f m，航向 %.2f°\n", body.sourceStep, body.measured(1), rad2deg(body.measured(2)));
            end
            if ctl.state == "done" && ~ctl.announced
                ctl.announced = true; fprintf("航路走完：保持深度，前进推力归零\n");
            end
    end
end
fprintf("连接结束（%s），最后物理确认步：%g；日志：%s\n", link.Bye, lastCommit, logFile);
end

function writeLog(file, event, value)
fprintf(file, "%s\n", jsonencode(struct("event", event, "data", value)));
end

% ---------------------------------------------------------------- 通道表与输出

function [table, sha] = channelTable(withSurge)
% 本示例登记的通道（oceansim.control-channels/1）：深度 → Fz、横滚 → Mx、俯仰 → My、航向 → Mz；航路模式另有前进 → Fx。
ch = @(id, name, axis, quantity) struct("id", id, "name", name, "output", struct("kind", "wrench", "axis", axis), ...
    "open", true, "closed", struct("quantity", quantity), "default", struct("mode", "closed", "target", 0));
channels = {ch("depth", "深度", "Fz", "depth"), ch("roll", "横滚", "Mx", "roll"), ...
            ch("pitch", "俯仰", "My", "pitch"), ch("heading", "航向", "Mz", "heading")};
if withSurge
    channels = [{struct("id", "surge", "name", "前进", "output", struct("kind", "wrench", "axis", "Fx"), "open", true, ...
        "closed", struct("quantity", "surgeSpeed", "maxHoldS", 1), "default", struct("mode", "open", "target", 0))}, channels];
end
table = struct("schema", "oceansim.control-channels/1", "id", "example-depth-heading", "name", "定深定向示例", ...
               "quantities", "oceansim-control-quantities-v1", "channels", {channels});
digest = java.security.MessageDigest.getInstance("SHA-256");
bytes = typecast(digest.digest(unicode2native(char(jsonencode(table)), "UTF-8")), "uint8");
sha = lower(reshape(dec2hex(bytes, 2)', 1, []));
end

function output = makeOutput(input, force, ctl, options, table, tableSha, quantities, revision, command)
closed = @(id, axis, target) struct("id", id, "mode", "closed", "axis", axis, "quantity", id, "target", target);
reference = struct("schemaVersion", 2, "policy", "channel-manual", "runId", input.runId, "entityId", input.entityId, ...
    "sourceStep", input.sourceStep, "inputId", input.inputId, "tableId", table.id, "tableSha256", tableSha, ...
    "dictionaryId", quantities.id, "dictionarySha256", quantities.sha256, "revision", revision, "commandId", command, ...  % NaN 编成 null
    "channels", {{closed("depth", "Fz", options.DepthM), closed("roll", "Mx", 0), closed("pitch", "My", 0), ...
                  closed("heading", "Mz", ctl.targetHeading)}});
output = struct("schemaVersion", 1, "runId", input.runId, "entityId", input.entityId, "sourceStep", input.sourceStep, ...
    "inputId", input.inputId, "force", reshape(force, 1, 6), "feedbackJson", "[]", "diagnosticCandidateJson", "null", ...
    "configurationJson", jsonencode(struct("editable", false, "applicationReference", reference)));
end

% ---------------------------------------------------------------- 控制器（状态机：运行 → 完成）

function ctl = newController(options, setup, vehicle)
% 增益倍数 k = 质量 / ReferenceMassKg，上限 = min(commandLimits, 质量 × 每公斤可用的力)；不知道质量时 k = 1、上限取 commandLimits。
authorityPerKg = [2.8, 1.4, 1.4, 0.06, 0.45, 0.45];       % 同 python/depth_heading.py 的 AUTHORITY_PER_KG
limits = reshape(setup.commandLimits, 1, []);
mass = 0;
if isstruct(vehicle) && isfield(vehicle, "massKg"), mass = vehicle.massKg; end
k = 1;
if mass > 0 && options.ReferenceMassKg > 0
    k = mass / options.ReferenceMassKg;
    limits = min(limits, mass * authorityPerKg);
end
ctl = struct("options", options, "dt", setup.stepSeconds, "limits", limits, "state", "running", "announced", false, ...
    "targetHeading", deg2rad(options.HeadingDeg), "waypoint", 2, "scale", k, "massKg", mass, ...
    "surge", min(k * options.SurgeN, limits(1)), ...
    "depth", newPid(k * options.KpDepth, k * options.KiDepth, k * options.KdDepth, limits(3)), ...
    "heading", newPid(k * options.KpHeading, k * options.KiHeading, k * options.KdHeading, limits(6)), ...
    "roll", newPid(k * options.KpRoll, 0, k * options.KdRoll, limits(4)), ...
    "pitch", newPid(k * options.KpPitch, k * options.KiPitch, k * options.KdPitch, limits(5)));
end

function [ctl, force] = controllerStep(ctl, frame)
force = [];
if isfield(frame, "measuredValid") && isstruct(frame.measuredValid) && isfield(frame.measuredValid, "values")
    valid = logical(frame.measuredValid.values);
    if numel(valid) >= 4 && ~all(valid(1:4)), return; end
end
m = frame.measured;                 % 平台的顺序：深度、航向、俯仰、横滚
depth = m(1); heading = m(2); pitch = m(3); roll = m(4);
o = ctl.options; surge = 0;
if ~isempty(o.Waypoints)
    if ~isfield(frame, "positionSource") || string(frame.positionSource) == "unavailable"
        error("depth_heading:position", "航路模式要位置：这次运行没有位置（正式测量下要装位置估计）；调试时可在新建仿真的高级参数里打开“理想测量（调试）”。");
    end
    [ctl, wanted] = losHeading(ctl, frame.positionNedM(1), frame.positionNedM(2));
    if isnan(wanted)
        ctl.state = "done";
    else
        ctl.targetHeading = wanted; surge = ctl.surge;
    end
end
[ctl.depth, fz] = pidUpdate(ctl.depth, o.DepthM - depth, depth, ctl.dt, false);
[ctl.heading, mz] = pidUpdate(ctl.heading, wrapAngle(ctl.targetHeading - heading), heading, ctl.dt, true);
[ctl.roll, mx] = pidUpdate(ctl.roll, -roll, roll, ctl.dt, true);
[ctl.pitch, my] = pidUpdate(ctl.pitch, -pitch, pitch, ctl.dt, true);
force = [surge, 0, fz, mx, my, mz];
end

function [ctl, heading] = losHeading(ctl, north, east)
% 视线法（LOS）：期望航向 = 航段方向 + atan(−横向偏差 / 前视距离)；进入到达圆就切下一段，走完返回 NaN。
p = ctl.options.Waypoints; heading = NaN;
while ctl.waypoint <= size(p, 1) && hypot(p(ctl.waypoint, 1) - north, p(ctl.waypoint, 2) - east) <= ctl.options.AcceptM
    ctl.waypoint = ctl.waypoint + 1;
end
if ctl.waypoint > size(p, 1), return; end
a = p(ctl.waypoint - 1, :); b = p(ctl.waypoint, :);
path = atan2(b(2) - a(2), b(1) - a(1));
cross = -(north - a(1)) * sin(path) + (east - a(2)) * cos(path);      % 在航段右侧为正
heading = wrapAngle(path + atan2(-cross, ctl.options.LookaheadM));
end

% ---------------------------------------------------------------- PID

function pid = newPid(kp, ki, kd, limit)
pid = struct("kp", kp, "ki", ki, "kd", kd, "limit", limit, "tau", 0.3, "integral", 0, "last", NaN, "rate", 0, "elapsed", 0);
end

function [pid, out] = pidUpdate(pid, err, measurement, dt, angular)
% 离散 PID：输出限幅 + 抗饱和；微分取测量的变化率，只在读数变了的那一步更新，再过一阶低通（时间常数 tau）。
pid.elapsed = pid.elapsed + dt;
if isnan(pid.last)
    pid.last = measurement; pid.elapsed = 0;
elseif measurement ~= pid.last
    change = measurement - pid.last;
    if angular, change = wrapAngle(change); end
    alpha = pid.elapsed / (pid.tau + pid.elapsed);
    pid.rate = pid.rate + alpha * (change / pid.elapsed - pid.rate);
    pid.last = measurement; pid.elapsed = 0;
end
candidate = pid.integral + err * dt;
raw = pid.kp * err + pid.ki * candidate - pid.kd * pid.rate;
out = max(-pid.limit, min(pid.limit, raw));
if out == raw || (raw > 0) ~= (err > 0)
    pid.integral = candidate;
end
end

function a = wrapAngle(a)
a = atan2(sin(a), cos(a));
end
