classdef GD32Client < handle

    properties
        Host char
        Port double
        Timeout double = 5
        tcp
        Connected logical = false
    end

    methods
        function obj = GD32Client(host, port)
            if nargin < 1, host = 'esp01s.local'; end
            if nargin < 2, port = 3333; end
            obj.Host = host;
            obj.Port = port;
        end

        function connect(obj)
            if obj.Connected, return; end
            obj.tcp = tcpclient(obj.Host, obj.Port, 'Timeout', obj.Timeout);
            obj.Connected = true;
        end

        function disconnect(obj)
            if ~obj.Connected, return; end
            delete(obj.tcp);
            obj.Connected = false;
        end

        function [ok, resp] = cmd(obj, cmd_str)
            if ~obj.Connected
                ok = false; resp = 'Not connected';
                return;
            end
            obj.tcp.writeline(cmd_str);
            line = obj.read_line(5000);
            if startsWith(line, 'OK')
                ok = true;
                resp = strtrim(line(4:end));
            elseif startsWith(line, 'ERR')
                ok = false;
                resp = strtrim(line(5:end));
            else
                ok = false;
                resp = line;
            end
        end

        function [ok, data] = cmd_bin(obj, cmd_str)
            if ~obj.Connected
                ok = false; data = [];
                return;
            end
            obj.tcp.writeline(cmd_str);
            line = obj.read_line();
            tokens = split(line);
            if length(tokens) < 4 || tokens{1} ~= "OK" || tokens{2} ~= "BIN"
                ok = false; data = line;
                return;
            end
            record_type = tokens{3};
            count = str2double(tokens{4});
            bytes = str2double(tokens{5});
            raw = read(obj.tcp, bytes, 'uint8');
            switch record_type
                case 'imu10'
                    data = typecast(raw, 'single');
                    data = reshape(data, 10, [])';
                case 'f32'
                    data = typecast(raw, 'single');
                case 'u16'
                    data = typecast(raw, 'uint16');
                case 'u8'
                    data = raw;
                otherwise
                    data = raw;
            end
            ok = true;
        end

        function line = read_line(obj, timeout_ms)
            if nargin < 2, timeout_ms = obj.Timeout * 1000; end
            buf = uint8([]);
            waited = 0;
            step = 10;
            while waited < timeout_ms
                while obj.tcp.BytesAvailable > 0
                    b = uint8(read(obj.tcp, 1));
                    if b == 10
                        line = strtrim(char(buf));
                        return;
                    end
                    buf(end+1) = b;
                end
                pause(0.01);
                waited = waited + step;
            end
            error('read_line timed out');
        end

        function delete(obj)
            obj.disconnect();
        end
    end
end
