classdef LinkClient < handle
    % 接入框架的 MATLAB 客户端（SDK 1.3）：TCP、JSON 编码，只用 MATLAB 自带的 tcpclient、jsonencode、jsondecode（R2020b 起）。
    % 协议与 python/linkfw.py、csharp/LinkClient.cs 相同（docs/协议/外部算法接入契约-v1.md 第 1、2 节）。
    % 本仓库的持续集成没有 MATLAB，这份代码由人在 MATLAB 里验证；Python、C# 两个版本在自动测试里跑。
    %
    %   link = LinkClient("my-controller", "control-runtime-v1", Port=6100);   % 握手
    %   while true
    %       [channel, period, body, ok] = link.receive();      % 一条报文；运行结束时 ok 为 false，原因在 link.Bye
    %       if ~ok, break; end
    %       if channel == "control.input", ...; link.publish("control.output", output, period); end
    %   end
    %   link.close();
    %
    % - 接 control-runtime-v1 时自动声明 observation-source.v1，握手里报 "linkfw-matlab 1.3"；
    % - 多参与者运行：Identity（control | observer | director）、Participants；都不写时取环境变量 OCEANSIM_LINK_PARTICIPANTS；
    % - 旧平台回 expected-hello 时去掉新字段再握手一次；
    % - 令牌：Token，或环境变量 OCEANSIM_LINK_TOKEN（从别的机器接入时要带）；用了新字段时自动心跳。

    properties (Constant)
        SdkVersion = "1.3"
        ControlPoint = "control-runtime-v1"
        ObservationSource = "observation-source.v1"
    end
    properties (SetAccess = private)
        Welcome            % 握手答复（结构体）
        Bye = ""           % 结束原因
        Capabilities = string.empty   % 平台接受的能力声明
        Channels = string.empty       % 平台授予的通道名
    end
    properties (Access = private)
        Socket
        Ids                % 通道名 → 通道号
        Names              % 通道号 → 通道名
        Instance = 0
        Heartbeat = 0
        LastSent
    end

    methods
        function obj = LinkClient(name, point, options)
            arguments
                name (1,1) string
                point string = string.empty
                options.Host (1,1) string = "127.0.0.1"
                options.Port (1,1) double = 6100
                options.Subscribes string = string.empty
                options.Capabilities string = string.empty
                options.Identity string = string.empty
                options.Participants string = string.empty
                options.Version (1,1) string = ""
                options.Timeout (1,1) double = 10
                options.Token (1,1) string = ""
                options.HeartbeatSeconds (1,1) double = -1
            end
            capabilities = options.Capabilities;
            if any(point == LinkClient.ControlPoint) && ~any(capabilities == LinkClient.ObservationSource)
                capabilities(end + 1) = LinkClient.ObservationSource;
            end
            version = options.Version;
            if strlength(version) == 0, version = "linkfw-matlab " + LinkClient.SdkVersion; end
            hello = struct("protocol", 1, "name", name, "version", version, "language", "matlab", "instance", 0, ...
                           "points", {cellstr(point)}, "subscribes", {cellstr(options.Subscribes)});
            identity = options.Identity;
            participants = options.Participants;
            if isempty(identity) && isempty(participants)
                listed = strtrim(split(string(getenv("OCEANSIM_LINK_PARTICIPANTS")), ","));
                participants = listed(strlength(listed) > 0)';
            end
            declared = ~isempty(identity) || ~isempty(participants);
            if ~isempty(identity), hello.identity = identity(1); end
            if ~isempty(participants), hello.participants = cellstr(participants); end
            token = options.Token;
            if strlength(token) == 0, token = string(getenv("OCEANSIM_LINK_TOKEN")); end
            if strlength(token) > 0, hello.token = token; end
            if ~isempty(capabilities), hello.capabilities = cellstr(capabilities); end

            obj.Socket = tcpclient(options.Host, options.Port, "Timeout", options.Timeout);
            obj.sendFrame(1, 0, struct("hello", hello));
            while true
                [channel, ~, body] = obj.readFrame();
                if isempty(channel), error("LinkClient:closed", "握手时连接被关闭"); end
                if channel ~= 1, continue; end
                if isfield(body, "reject")
                    reason = string(body.reject.reason);
                    if reason == "expected-hello" && (isfield(hello, "identity") || isfield(hello, "participants") || isfield(hello, "capabilities"))
                        if isfield(hello, "identity") || isfield(hello, "participants")
                            hello = rmfield(hello, intersect(fieldnames(hello), {'identity', 'participants'}));
                            declared = false;
                        else
                            hello = rmfield(hello, 'capabilities'); capabilities = string.empty;
                        end
                        obj.sendFrame(1, 0, struct("hello", hello));
                        continue;
                    end
                    detail = "";
                    if isfield(body.reject, "detail"), detail = string(body.reject.detail); end
                    error("LinkClient:rejected", "平台拒绝了：%s %s", reason, detail);
                end
                if isfield(body, "welcome"), obj.Welcome = body.welcome; break; end
            end
            obj.Capabilities = capabilities;
            obj.Ids = containers.Map("KeyType", "char", "ValueType", "double");
            obj.Names = containers.Map("KeyType", "double", "ValueType", "char");
            channels = obj.Welcome.channels;
            for i = 1:numel(channels)
                if iscell(channels), c = channels{i}; else, c = channels(i); end
                obj.Ids(char(c.name)) = double(c.id); obj.Names(double(c.id)) = char(c.name);
                obj.Channels(end + 1) = string(c.name);
            end
            if declared && isfield(obj.Welcome, "instance"), obj.Instance = double(obj.Welcome.instance); end
            if options.HeartbeatSeconds >= 0
                obj.Heartbeat = options.HeartbeatSeconds;
            elseif declared
                obj.Heartbeat = 2;
            end
            obj.LastSent = tic;
        end

        function [channel, period, body, ok] = receive(obj)
            % 收一条数据报文（控制通道的 ping/pong 在这里处理）；运行结束（平台发 bye 或断开）时 ok 为 false。
            channel = ""; period = 0; body = struct(); ok = false;
            while true
                % 先等到有数据再读：tcpclient 的 read 等满 Timeout 还没收到就当连接断了，
                % 而桌面端可能先接入、过一会儿才开始运行。要中止就按 Ctrl+C。
                while obj.Socket.NumBytesAvailable == 0
                    if obj.Heartbeat > 0 && toc(obj.LastSent) >= obj.Heartbeat, obj.ping(); end
                    pause(0.001);
                end
                [id, p, b] = obj.readFrame();
                if isempty(id), return; end
                if id == 1
                    if isfield(b, "bye"), obj.Bye = string(b.bye.reason); return; end
                    if isfield(b, "ping"), obj.sendFrame(1, 0, struct("pong", b.ping)); end
                    continue;
                end
                if ~isKey(obj.Names, id), continue; end
                channel = string(obj.Names(id)); period = p; body = b; ok = true;
                return;
            end
        end

        function [period, data, ok] = nextPeriod(obj)
            % 收到一个周期为止（平台每个周期最后发 host.clock）；data 的字段是通道名（点换成下划线）。
            data = struct(); period = 0;
            while true
                [channel, p, body, ok] = obj.receive();
                if ~ok, return; end
                if channel == "host.clock", period = p; return; end
                data.(strrep(channel, ".", "_")) = body;
            end
        end

        function yes = has(obj, channel)
            yes = isKey(obj.Ids, char(channel));
        end

        function publish(obj, channel, body, period)
            if ~obj.has(channel), error("LinkClient:channel", "没有被授予这个通道：%s", channel); end
            obj.sendFrame(obj.Ids(char(channel)), period, body);
        end

        function ping(obj)
            obj.sendFrame(1, 0, struct("ping", struct("nonce", 1)));
        end

        function close(obj)
            if isempty(obj.Socket), return; end
            try, obj.sendFrame(1, 0, struct("bye", struct("reason", "done"))); catch, end
            obj.Socket = [];
        end
        function delete(obj), obj.close(); end
    end

    methods (Access = private)
        function sendFrame(obj, channel, period, body)
            payload = unicode2native(char(jsonencode(body)), "UTF-8");
            instance = obj.Instance;
            if channel == 1, instance = 0; end
            head = [uint8('LKFW'), uint8(1), uint8(1), typecast(uint16(channel), "uint8"), typecast(uint16(instance), "uint8"), ...
                    uint8([0 0]), typecast(uint32(period), "uint8"), typecast(uint32(numel(payload)), "uint8"), uint8([0 0]), typecast(uint16(1), "uint8")];
            write(obj.Socket, [head, payload]);                % 版本 1，JSON 编码；typecast 在 x86 / ARM 上都是小端
            obj.LastSent = tic;
        end
        function [channel, period, body] = readFrame(obj)
            channel = []; period = 0; body = struct();
            try
                head = read(obj.Socket, 24, "uint8");
            catch
                return;
            end
            if numel(head) < 24 || ~isequal(char(head(1:4)), 'LKFW'), return; end
            channel = double(typecast(uint8(head(7:8)), "uint16"));
            period = double(typecast(uint8(head(13:16)), "uint32"));
            length = double(typecast(uint8(head(17:20)), "uint32"));
            if length > 0
                payload = read(obj.Socket, length, "uint8");
                body = jsondecode(native2unicode(uint8(payload), "UTF-8"));
            end
        end
    end
end
