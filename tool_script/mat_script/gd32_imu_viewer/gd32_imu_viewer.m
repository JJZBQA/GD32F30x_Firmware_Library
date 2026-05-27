function gd32_imu_viewer()
% GD32 IMU 实时采集器
% 连接 GD32F303 + ESP01s 下位机，轮询 GET IMU 并实时显示 10 轴波形
%
% 用法:
%   在 MATLAB 中运行:
%       gd32_imu_viewer
%
% 或直接双击此文件。

    %% 默认参数
    HOST = 'esp01s.local';
    PORT = 3333;
    DEFAULT_FS = 100;
    MAX_POINTS = 10000;
    X_WINDOW = 5;  % X 轴时间窗口 (秒)

    %% 状态变量
    dev = [];
    running = false;
    timer_obj = [];
    buf = zeros(0, 10);      % 缓存所有数据 [N×10]
    t_host = zeros(0, 1);    % 时间戳
    drop_count = 0;
    sample_count = 0;
    h_ani = gobjects(10, 1);

    %% 创建 GUI
    fig = figure('Name', 'GD32 IMU 实时采集器', 'NumberTitle', 'off', ...
                 'Position', [200, 200, 900, 600], 'MenuBar', 'none', ...
                 'ToolBar', 'none', 'CloseRequestFcn', @on_close);

    %% 连接面板
    uicontrol('Style', 'text', 'String', '主机:', ...
              'Position', [10, 560, 50, 22], 'HorizontalAlignment', 'right');
    h_host = uicontrol('Style', 'edit', 'String', HOST, ...
                       'Position', [65, 560, 140, 22]);
    uicontrol('Style', 'text', 'String', '端口:', ...
              'Position', [210, 560, 40, 22], 'HorizontalAlignment', 'right');
    h_port = uicontrol('Style', 'edit', 'String', num2str(PORT), ...
                       'Position', [255, 560, 50, 22]);
    h_connect = uicontrol('Style', 'pushbutton', 'String', '连接', ...
                          'Position', [320, 560, 60, 24], 'Callback', @on_connect);
    h_disconnect = uicontrol('Style', 'pushbutton', 'String', '断开', ...
                             'Position', [385, 560, 60, 24], ...
                             'Enable', 'off', 'Callback', @on_disconnect);

    %% 采集控制面板
    uicontrol('Style', 'text', 'String', '频率 (Hz):', ...
              'Position', [10, 525, 80, 22], 'HorizontalAlignment', 'right');
    h_freq = uicontrol('Style', 'edit', 'String', num2str(DEFAULT_FS), ...
                       'Position', [95, 525, 60, 22]);
    h_start = uicontrol('Style', 'pushbutton', 'String', '开始', ...
                        'Position', [170, 525, 60, 24], ...
                        'Enable', 'off', 'Callback', @on_start);
    h_stop = uicontrol('Style', 'pushbutton', 'String', '停止', ...
                       'Position', [235, 525, 60, 24], ...
                       'Enable', 'off', 'Callback', @on_stop);
    h_save = uicontrol('Style', 'pushbutton', 'String', '保存', ...
                       'Position', [310, 525, 60, 24], ...
                       'Enable', 'off', 'Callback', @on_save);

    %% 显示控制
    uicontrol('Style', 'text', 'String', '显示:', ...
              'Position', [400, 525, 40, 22], 'HorizontalAlignment', 'right');
    h_group = uicontrol('Style', 'popupmenu', ...
                        'String', {'全部 (10轴)', '加速度 (ax,ay,az)', ...
                                   '陀螺仪 (gx,gy,gz)', '磁力计 (mx,my,mz)', ...
                                   '压力'}, ...
                        'Position', [445, 525, 120, 22], ...
                        'Callback', @on_group_change);

    h_xwindow = uicontrol('Style', 'popupmenu', ...
                          'String', {'5 秒', '10 秒', '30 秒', '全部'}, ...
                          'Position', [580, 525, 80, 22]);

    %% 状态栏
    h_status = uicontrol('Style', 'text', ...
                         'String', '● 未连接', ...
                         'Position', [10, 4, 450, 20], ...
                         'HorizontalAlignment', 'left', ...
                         'ForegroundColor', [0.7, 0, 0]);

    %% 坐标轴
    ax = axes('Position', [0.08, 0.08, 0.88, 0.75]);
    xlabel('时间 (s)'); ylabel('幅值'); grid on; hold on;
    colors = feval('lines', 10);
    labels = {'ax','ay','az','gx','gy','gz','mx','my','mz','P'};
    for i = 1:10
        h_ani(i) = animatedline(ax, 'Color', colors(i,:), ...
                                'LineWidth', 1, 'DisplayName', labels{i});
    end
    legend('Location', 'eastoutside', 'FontSize', 8);
    title('IMU 实时数据 (localhost time)');

    %% ========== 回调函数 ==========

    function on_connect(~, ~)
        host = get(h_host, 'String');
        port = str2double(get(h_port, 'String'));
        if isnan(port) || port < 1
            set(h_status, 'String', '● 端口无效', 'ForegroundColor', [0.7,0,0]);
            return;
        end
        try
            dev = GD32Client(host, port);
            dev.connect();
            pause(0.2);
            % 验证连接
            [ok, ~] = dev.cmd('PING');
            if ~ok
                error('PING failed');
            end
            set(h_status, 'String', sprintf('● 已连接 %s:%d', host, port), ...
                          'ForegroundColor', [0, 0.5, 0]);
            set(h_connect, 'Enable', 'off');
            set(h_disconnect, 'Enable', 'on');
            set(h_start, 'Enable', 'on');
            set(h_save, 'Enable', 'on');
        catch e
            set(h_status, 'String', sprintf('● 连接失败: %s', e.message), ...
                          'ForegroundColor', [0.7, 0, 0]);
        end
    end

    function on_disconnect(~, ~)
        stop_capture();
        if ~isempty(dev)
            dev.disconnect();
        end
        set(h_status, 'String', '● 已断开', 'ForegroundColor', [0.7, 0, 0]);
        set(h_connect, 'Enable', 'on');
        set(h_disconnect, 'Enable', 'off');
        set(h_start, 'Enable', 'off');
        set(h_stop, 'Enable', 'off');
    end

    function on_start(~, ~)
        if isempty(dev) || ~dev.Connected
            return;
        end
        freq = str2double(get(h_freq, 'String'));
        if isnan(freq) || freq < 1 || freq > 1000
            set(h_status, 'String', '● 频率无效 (1-1000 Hz)', ...
                          'ForegroundColor', [0.7, 0, 0]);
            return;
        end
        start_capture(freq);
    end

    function on_stop(~, ~)
        stop_capture();
    end

    function on_group_change(~, ~)
        idx = get(h_group, 'Value');
        switch idx
            case 1, show_idx = 1:10;  % 全部
            case 2, show_idx = 1:3;   % 加速度
            case 3, show_idx = 4:6;   % 陀螺仪
            case 4, show_idx = 7:9;   % 磁力计
            case 5, show_idx = 10;    % 压力
        end
        ax_cla();
        colors = feval('lines', length(show_idx));
        for k = 1:length(show_idx)
            i = show_idx(k);
            h_ani(i) = animatedline(ax, 'Color', colors(k,:), ...
                                    'LineWidth', 1, 'DisplayName', labels{i});
            % 重绘已有数据
            if ~isempty(t_host)
                for j = 1:length(t_host)
                    addpoints(h_ani(i), t_host(j), buf(j,i));
                end
            end
        end
        legend('Location', 'eastoutside', 'FontSize', 8);
        drawnow;
    end

    function on_save(~, ~)
        if isempty(buf)
            return;
        end
        [file, path] = uiputfile('*.mat', '保存 IMU 数据', ...
                                  sprintf('imu_data_%s.mat', ...
                                          datestr(now, 'yyyy-mm-dd_HH-MM-SS')));
        if isequal(file, 0)
            return;
        end
        data = buf;
        time = t_host;
        fs_used = str2double(get(h_freq, 'String'));
        save(fullfile(path, file), 'data', 'time', 'fs_used');
        set(h_status, 'String', sprintf('● 已保存: %s (%d 样本)', file, size(data,1)), ...
                      'ForegroundColor', [0, 0.5, 0]);
    end

    function on_close(~, ~)
        stop_capture();
        if ~isempty(dev)
            dev.disconnect();
        end
        uiresume(fig);
        delete(fig);
    end

    %% ========== 采集核心 ==========

    function start_capture(freq)
        if running
            return;
        end
        running = true;
        sample_count = 0;
        drop_count = 0;
        set(h_start, 'Enable', 'off');
        set(h_stop, 'Enable', 'on');
        set(h_freq, 'Enable', 'off');
        set(h_status, 'String', sprintf('● 采集中  %d Hz', freq), ...
                      'ForegroundColor', [0, 0, 0.7]);

        timer_obj = timer('ExecutionMode', 'fixedRate', ...
                          'Period', 1/freq, ...
                          'TimerFcn', @poll_imu, ...
                          'ErrorFcn', @on_timer_error);
        start(timer_obj);
    end

    function stop_capture()
        if ~running
            return;
        end
        running = false;
        if ~isempty(timer_obj) && isvalid(timer_obj)
            stop(timer_obj);
            delete(timer_obj);
        end
        timer_obj = [];
        set(h_start, 'Enable', 'on');
        set(h_stop, 'Enable', 'off');
        set(h_freq, 'Enable', 'on');
        set(h_status, 'String', sprintf('● 已停止  (%d 样本, 丢失 %d)', ...
                      sample_count, drop_count), ...
                      'ForegroundColor', [0.5, 0.5, 0]);
    end

    function poll_imu(~, ~)
        if ~running || isempty(dev) || ~dev.Connected
            stop_capture();
            return;
        end
        try
            [ok, data] = dev.cmd_bin('GET IMU');
            if ~ok
                drop_count = drop_count + 1;
                return;
            end
            sample_count = sample_count + 1;
            t_now = sample_count;
            if t_now > MAX_POINTS
                buf(1,:) = [];
                t_host(1) = [];
            end
            buf(end+1, :) = data;
            t_host(end+1) = t_now;

            % 更新 animatedline
            for i = 1:10
                addpoints(h_ani(i), t_now / 100, data(i));
            end

            % 自动 X 轴滚动
            wins = get(h_xwindow, 'Value');
            switch wins
                case 1, xlim(ax, [max(0, t_now/100 - 5), t_now/100 + 0.5]);
                case 2, xlim(ax, [max(0, t_now/100 - 10), t_now/100 + 0.5]);
                case 3, xlim(ax, [max(0, t_now/100 - 30), t_now/100 + 0.5]);
                case 4, % 全部
            end

            drawnow limitrate;
        catch e
            drop_count = drop_count + 1;
            if mod(drop_count, 10) == 1
                set(h_status, 'String', sprintf('● 采集错误: %s', e.message), ...
                              'ForegroundColor', [0.7, 0, 0]);
                stop_capture();
            end
        end
    end

    function on_timer_error(~, ~)
        if running
            set(h_status, 'String', '● 定时器错误，停止采集', ...
                          'ForegroundColor', [0.7, 0, 0]);
            stop_capture();
        end
    end

    function ax_cla()
        cla(ax);
        xlabel('时间 (s)'); ylabel('幅值'); grid on; hold on;
    end

    uiwait(fig);
end
