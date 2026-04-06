function bt_track_viewer_legacy_classic()
state.serialObj = [];
state.monitorTimer = [];
state.replayTimer = [];
state.isReplay = false;
state.replayLines = strings(0, 1);
state.replayIndex = 1;
state.rawLog = strings(0, 1);
state.samples = emptySampleTable();
state.trackX = zeros(0, 1);
state.trackY = zeros(0, 1);
state.packetTimes = datetime.empty(0, 1);
state.lastPacketClock = NaT;
state.lastValidClock = NaT;
state.lastEvent = "";
state.lastStatus = "Disconnected";
state.malformedCount = 0;
state.lastTelemetry = emptyTelemetry();
state.lastRenderablePose = emptyTelemetry();
state.hasPendingLegacyPosition = false;
state.pendingLegacyPosition = [NaN, NaN, NaN];
state.defaultAxisRange = 1.2;
state.plotDirty = true;
state.uiDirty = true;
state.lastPlotCount = 0;

ui = buildUi();
refreshPortList();
refreshUi(true);

state.monitorTimer = timer( ...
    "ExecutionMode", "fixedSpacing", ...
    "Period", 0.10, ...
    "BusyMode", "drop", ...
    "TimerFcn", @onMonitorTick);
start(state.monitorTimer);

    function ui = buildUi()
        fig = figure( ...
            "Name", "Bluetooth Track Viewer (Legacy Classic)", ...
            "NumberTitle", "off", ...
            "MenuBar", "none", ...
            "ToolBar", "none", ...
            "Color", [0.96, 0.96, 0.96], ...
            "Position", [100, 80, 1450, 820], ...
            "CloseRequestFcn", @onClose);
        ui.fig = fig;

        topPanel = uipanel(fig, "Units", "normalized", "Position", [0.02, 0.88, 0.96, 0.10], ...
            "BackgroundColor", [0.96, 0.96, 0.96], "BorderType", "none");
        plotPanel = uipanel(fig, "Title", "Trajectory", "Units", "normalized", "Position", [0.02, 0.06, 0.71, 0.79], ...
            "BackgroundColor", [0.96, 0.96, 0.96]);
        sidePanel = uipanel(fig, "Units", "normalized", "Position", [0.75, 0.06, 0.23, 0.79], ...
            "BackgroundColor", [0.96, 0.96, 0.96], "BorderType", "none");

        uicontrol(topPanel, "Style", "text", "String", "COM", "Units", "normalized", ...
            "Position", [0.00, 0.20, 0.05, 0.60], "BackgroundColor", [0.96, 0.96, 0.96], ...
            "FontWeight", "bold", "FontSize", 14, "HorizontalAlignment", "left");

        ui.portPopup = uicontrol(topPanel, "Style", "popupmenu", "String", {'No COM'}, "Value", 1, ...
            "Units", "normalized", "Position", [0.06, 0.15, 0.10, 0.70], "FontSize", 13, "BackgroundColor", [1, 1, 1]);
        ui.portEdit = uicontrol(topPanel, "Style", "edit", "String", "", ...
            "Units", "normalized", "Position", [0.17, 0.15, 0.07, 0.70], "FontSize", 12, ...
            "BackgroundColor", [1, 1, 1], "TooltipString", "Optional manual COM, such as COM18");
        ui.connectButton = topButton(topPanel, "Connect", [0.25, 0.15, 0.08, 0.70], @onConnect);
        ui.disconnectButton = topButton(topPanel, "Disconnect", [0.34, 0.15, 0.08, 0.70], @onDisconnect);
        ui.clearButton = topButton(topPanel, "Clear", [0.43, 0.15, 0.07, 0.70], @onClear);
        ui.saveButton = topButton(topPanel, "Save Log", [0.51, 0.15, 0.08, 0.70], @onSave);
        ui.replayButton = topButton(topPanel, "Replay", [0.60, 0.15, 0.07, 0.70], @onReplay);
        ui.refreshButton = topButton(topPanel, "Refresh COM", [0.68, 0.15, 0.09, 0.70], @onRefreshPorts);
        ui.statusLamp = uipanel(topPanel, "Units", "normalized", "Position", [0.79, 0.18, 0.04, 0.64], ...
            "BackgroundColor", [0.8, 0.2, 0.2], "BorderType", "line");
        ui.statusLabel = uicontrol(topPanel, "Style", "text", "String", "Disconnected", "Units", "normalized", ...
            "Position", [0.84, 0.18, 0.15, 0.64], "BackgroundColor", [0.96, 0.96, 0.96], ...
            "FontSize", 12, "HorizontalAlignment", "right");

        ui.axes = axes(plotPanel, "Units", "normalized", "Position", [0.08, 0.10, 0.86, 0.84], ...
            "Box", "on", "XGrid", "on", "YGrid", "on", "FontSize", 12);
        title(ui.axes, "X-Y Trajectory");
        xlabel(ui.axes, "X (m)");
        ylabel(ui.axes, "Y (m)");
        axis(ui.axes, "equal");
        hold(ui.axes, "on");
        xlim(ui.axes, [-state.defaultAxisRange, state.defaultAxisRange]);
        ylim(ui.axes, [-state.defaultAxisRange, state.defaultAxisRange]);
        ui.historyLine = plot(ui.axes, nan, nan, "-", "LineWidth", 2, "Color", [0.07, 0.34, 0.61], "Visible", "off");
        ui.historyPoints = plot(ui.axes, nan, nan, "o", "LineStyle", "none", "MarkerSize", 6, ...
            "MarkerFaceColor", [0.07, 0.34, 0.61], "MarkerEdgeColor", [0.07, 0.34, 0.61], "Visible", "off");
        ui.currentMarker = plot(ui.axes, nan, nan, "o", "LineStyle", "none", "MarkerSize", 10, ...
            "MarkerFaceColor", [0.89, 0.33, 0.15], "MarkerEdgeColor", [0.35, 0.14, 0.05], "LineWidth", 1.5, "Visible", "off");
        ui.headingArrow = quiver(ui.axes, nan, nan, nan, nan, 0, "LineWidth", 2, "Color", [0.1, 0.55, 0.25], ...
            "MaxHeadSize", 3, "Visible", "off");

        telemetryPanel = uipanel(sidePanel, "Title", "Telemetry", "Units", "normalized", "Position", [0.03, 0.39, 0.94, 0.58], ...
            "BackgroundColor", [0.96, 0.96, 0.96]);
        commandPanel = uipanel(sidePanel, "Title", "Bluetooth Control", "Units", "normalized", "Position", [0.03, 0.03, 0.94, 0.33], ...
            "BackgroundColor", [0.96, 0.96, 0.96]);

        names = {"x","y","z","yaw","mode","stage","valid","last_update","packet_rate","status","malformed","point_count","last_plot_count","last_event"};
        labels = {"X","Y","Z","Yaw","Mode","Stage","Valid","Last Update","Packet Rate","Status","Malformed","Point Count","Last Plot Count","Last Event"};
        ui.infoValues = struct();
        rowHeight = 0.065;
        topY = 0.90;
        for k = 1:numel(names)
            y = topY - k * rowHeight;
            uicontrol(telemetryPanel, "Style", "text", "String", labels{k}, "Units", "normalized", ...
                "Position", [0.05, y, 0.34, rowHeight * 0.9], "BackgroundColor", [0.96, 0.96, 0.96], ...
                "FontWeight", "bold", "FontSize", 12, "HorizontalAlignment", "left");
            ui.infoValues.(names{k}) = uicontrol(telemetryPanel, "Style", "text", "String", "--", "Units", "normalized", ...
                "Position", [0.42, y, 0.53, rowHeight * 0.9], "BackgroundColor", [0.96, 0.96, 0.96], ...
                "FontSize", 12, "HorizontalAlignment", "left");
        end

        commandButton(commandPanel, "1", [0.05, 0.76, 0.27, 0.16], '1');
        commandButton(commandPanel, "2", [0.37, 0.76, 0.27, 0.16], '2');
        commandButton(commandPanel, "3", [0.69, 0.76, 0.27, 0.16], '3');
        commandButton(commandPanel, "4", [0.05, 0.56, 0.27, 0.16], '4');
        commandButton(commandPanel, "5", [0.37, 0.56, 0.27, 0.16], '5');
        commandButton(commandPanel, "6", [0.69, 0.56, 0.27, 0.16], '6');
        commandButton(commandPanel, "7", [0.05, 0.36, 0.27, 0.16], '7');
        commandButton(commandPanel, "H to NAV", [0.37, 0.36, 0.59, 0.16], 'H');
        commandButton(commandPanel, "F", [0.05, 0.16, 0.27, 0.16], 'F');
        commandButton(commandPanel, "B", [0.37, 0.16, 0.27, 0.16], 'B');
        commandButton(commandPanel, "S", [0.69, 0.16, 0.27, 0.16], 'S');
        commandButton(commandPanel, "L", [0.05, 0.01, 0.27, 0.12], 'L');
        commandButton(commandPanel, "R", [0.37, 0.01, 0.27, 0.12], 'R');
        ui.customCmdEdit = uicontrol(commandPanel, "Style", "edit", "String", "", "Units", "normalized", ...
            "Position", [0.69, 0.01, 0.15, 0.12], "BackgroundColor", [1, 1, 1], "FontSize", 12);
        ui.customSendButton = uicontrol(commandPanel, "Style", "pushbutton", "String", "Send", "Units", "normalized", ...
            "Position", [0.85, 0.01, 0.11, 0.12], "FontSize", 11, "Callback", @onSendCustom);
    end

    function handle = topButton(parent, label, pos, callbackFn)
        handle = uicontrol(parent, "Style", "pushbutton", "String", label, "Units", "normalized", ...
            "Position", pos, "FontSize", 12, "Callback", callbackFn);
    end

    function commandButton(parent, label, pos, cmd)
        uicontrol(parent, "Style", "pushbutton", "String", label, "Units", "normalized", ...
            "Position", pos, "FontSize", 12, "Callback", @(~, ~) sendBluetoothCommand(cmd));
    end

    function markUiDirty(plotAlso)
        if nargin < 1
            plotAlso = false;
        end
        state.uiDirty = true;
        if plotAlso
            state.plotDirty = true;
        end
    end

    function tableOut = emptySampleTable()
        tableOut = table('Size', [0, 10], ...
            'VariableTypes', {'datetime','string','double','string','string','logical','double','double','double','double'}, ...
            'VariableNames', {'pc_time','robot_id','dev_millis','mode','stage','valid','x','y','z','yaw'});
    end

    function telemetry = emptyTelemetry()
        telemetry = struct("robot_id", "", "dev_millis", NaN, "mode", "", "stage", "", ...
            "valid", false, "x", NaN, "y", NaN, "z", NaN, "yaw", NaN);
    end

    function refreshPortList(~, ~)
        ports = serialportlist("available");
        currentSelection = getSelectedPopupPort();
        manualPort = getManualPort();
        if isempty(ports)
            set(ui.portPopup, "String", {'No COM'}, "Value", 1);
            if strlength(manualPort) == 0
                set(ui.portEdit, "String", "");
            end
            return;
        end
        ports = string(ports(:));
        portsCell = cellstr(ports);
        set(ui.portPopup, "String", portsCell);
        matchIdx = find(ports == currentSelection, 1);
        if isempty(matchIdx)
            matchIdx = 1;
        end
        set(ui.portPopup, "Value", matchIdx);
        if strlength(manualPort) == 0
            set(ui.portEdit, "String", char(ports(matchIdx)));
        end
    end

    function onRefreshPorts(~, ~)
        refreshPortList();
        state.lastEvent = "COM list refreshed";
        markUiDirty(false);
    end

    function onConnect(~, ~)
        stopReplay(false);
        refreshPortList();
        portName = resolvePortName();
        if strlength(portName) == 0 || portName == "No COM"
            errordlg("No Bluetooth COM port is available.", "Connect Error");
            return;
        end
        disconnectSerial(false);
        try
            state.serialObj = serialport(char(portName), 115200, "Timeout", 1);
            configureTerminator(state.serialObj, "LF");
            flush(state.serialObj);
            configureCallback(state.serialObj, "terminator", @onSerialLine);
            state.lastStatus = "Connected: " + portName + " (classic)";
            state.lastEvent = "Connected " + portName;
            markUiDirty(false);
        catch exc
            state.serialObj = [];
            state.lastStatus = "Connect failed";
            state.lastEvent = "Connect error: " + string(exc.message);
            markUiDirty(false);
            errordlg(char(exc.message), "Connect Error");
        end
    end

    function onDisconnect(~, ~)
        stopReplay(false);
        disconnectSerial(true);
    end

    function onSendCustom(~, ~)
        cmdText = string(strtrim(get(ui.customCmdEdit, "String")));
        if strlength(cmdText) ~= 1
            errordlg("Send supports exactly one character, such as 1, 3, F, or H.", "Command Error");
            return;
        end
        sendBluetoothCommand(char(cmdText));
        set(ui.customCmdEdit, "String", "");
    end

    function sendBluetoothCommand(cmdChar)
        if state.isReplay
            errordlg("Command send is disabled during replay.", "Command Error");
            return;
        end
        if isempty(state.serialObj) || ~isvalid(state.serialObj)
            errordlg("Connect the Bluetooth COM port before sending commands.", "Command Error");
            return;
        end
        try
            write(state.serialObj, uint8(cmdChar), "uint8");
            state.lastEvent = "Sent command: " + string(cmdChar);
            state.lastStatus = "Connected (classic tx/rx)";
            markUiDirty(false);
        catch exc
            state.lastEvent = "Send error: " + string(exc.message);
            markUiDirty(false);
            errordlg(char(exc.message), "Command Error");
        end
    end

    function disconnectSerial(updateState)
        if ~isempty(state.serialObj)
            try
                configureCallback(state.serialObj, "off");
            catch
            end
            try
                flush(state.serialObj);
            catch
            end
            try
                delete(state.serialObj);
            catch
            end
            state.serialObj = [];
        end
        if updateState
            state.lastStatus = "Disconnected";
            markUiDirty(false);
        end
    end

    function onClear(~, ~)
        clearSessionData();
        state.lastEvent = "Session cleared";
        markUiDirty(true);
    end

    function clearSessionData()
        state.rawLog = strings(0, 1);
        state.samples = emptySampleTable();
        state.trackX = zeros(0, 1);
        state.trackY = zeros(0, 1);
        state.packetTimes = datetime.empty(0, 1);
        state.lastPacketClock = NaT;
        state.lastValidClock = NaT;
        state.malformedCount = 0;
        state.lastTelemetry = emptyTelemetry();
        state.lastRenderablePose = emptyTelemetry();
        state.hasPendingLegacyPosition = false;
        state.pendingLegacyPosition = [NaN, NaN, NaN];
        state.lastPlotCount = 0;
        state.plotDirty = true;
        state.uiDirty = true;
    end

    function onSave(~, ~)
        if isempty(state.rawLog) && height(state.samples) == 0
            errordlg("There is no session data to save.", "Save Error");
            return;
        end
        [fileName, folderPath] = uiputfile("*.log", "Save Raw Log", "bt_session.log");
        if isequal(fileName, 0)
            return;
        end
        fullTarget = fullfile(folderPath, fileName);
        [targetFolder, baseName, ~] = fileparts(fullTarget);
        logPath = fullfile(targetFolder, [baseName, ".log"]);
        csvPath = fullfile(targetFolder, [baseName, ".csv"]);
        fid = fopen(logPath, "w");
        if fid < 0
            errordlg("Failed to open the raw log file for writing.", "Save Error");
            return;
        end
        cleanupObj = onCleanup(@() fclose(fid));
        if ~isempty(state.rawLog)
            fprintf(fid, "%s\n", char(strjoin(state.rawLog, newline)));
        end
        clear cleanupObj
        writetable(state.samples, csvPath);
        state.lastEvent = "Saved " + string(baseName);
        markUiDirty(false);
    end

    function onReplay(~, ~)
        [fileName, folderPath] = uigetfile("*.log", "Open Raw Log");
        if isequal(fileName, 0)
            return;
        end
        replayLines = string(readlines(fullfile(folderPath, fileName)));
        replayLines = replayLines(strlength(strtrim(replayLines)) > 0);
        if isempty(replayLines)
            errordlg("The selected log file is empty.", "Replay Error");
            return;
        end
        disconnectSerial(false);
        stopReplay(false);
        clearSessionData();
        state.isReplay = true;
        state.replayLines = replayLines;
        state.replayIndex = 1;
        state.lastStatus = "Replay: " + string(fileName);
        state.lastEvent = "Replay started";
        markUiDirty(true);
        state.replayTimer = timer("ExecutionMode", "fixedSpacing", "Period", 0.05, ...
            "BusyMode", "drop", "TimerFcn", @onReplayTick);
        start(state.replayTimer);
    end

    function stopReplay(updateState)
        if ~isempty(state.replayTimer)
            try
                stop(state.replayTimer);
            catch
            end
            try
                delete(state.replayTimer);
            catch
            end
            state.replayTimer = [];
        end
        state.isReplay = false;
        state.replayLines = strings(0, 1);
        state.replayIndex = 1;
        if updateState
            markUiDirty(true);
        end
    end

    function onReplayTick(~, ~)
        if ~ishandle(ui.fig)
            return;
        end
        if state.replayIndex > numel(state.replayLines)
            stopReplay(false);
            state.lastStatus = "Replay finished";
            state.lastEvent = "Replay finished";
            markUiDirty(true);
            return;
        end
        processProtocolLine(state.replayLines(state.replayIndex));
        state.replayIndex = state.replayIndex + 1;
    end

    function onSerialLine(src, ~)
        try
            line = string(strtrim(readline(src)));
        catch exc
            state.lastEvent = "Read error: " + string(exc.message);
            markUiDirty(false);
            return;
        end
        if strlength(line) == 0
            return;
        end
        processProtocolLine(line);
    end

    function processProtocolLine(line)
        line = string(strtrim(line));
        if strlength(line) == 0
            return;
        end
        state.rawLog(end + 1, 1) = line;
        processLegacyLine(line);
    end

    function appendTelemetrySample(telemetry)
        state.lastPacketClock = datetime("now");
        state.packetTimes(end + 1, 1) = state.lastPacketClock;
        state.packetTimes = state.packetTimes(seconds(state.lastPacketClock - state.packetTimes) <= 1);
        state.lastTelemetry = telemetry;
        newRow = table(state.lastPacketClock, string(telemetry.robot_id), telemetry.dev_millis, ...
            string(telemetry.mode), string(telemetry.stage), telemetry.valid, telemetry.x, telemetry.y, telemetry.z, telemetry.yaw, ...
            "VariableNames", state.samples.Properties.VariableNames);
        state.samples = [state.samples; newRow];
        if telemetry.valid
            state.lastValidClock = state.lastPacketClock;
            state.lastRenderablePose = telemetry;
            state.trackX(end + 1, 1) = telemetry.x;
            state.trackY(end + 1, 1) = telemetry.y;
            if ~state.isReplay && ~isempty(state.serialObj)
                state.lastStatus = "Connected (classic)";
            end
        end
        markUiDirty(true);
    end

    function processLegacyLine(line)
        [isPosition, xyz] = parseLegacyPositionLine(line);
        if isPosition
            if state.hasPendingLegacyPosition
                state.malformedCount = state.malformedCount + 1;
            end
            state.pendingLegacyPosition = xyz;
            state.hasPendingLegacyPosition = true;
            return;
        end
        [isYaw, yawValue] = parseLegacyYawLine(line);
        if isYaw
            if state.hasPendingLegacyPosition
                telemetry = emptyTelemetry();
                telemetry.robot_id = "legacy";
                telemetry.mode = "LEGACY";
                telemetry.stage = "LEGACY";
                telemetry.valid = true;
                telemetry.x = state.pendingLegacyPosition(1);
                telemetry.y = state.pendingLegacyPosition(2);
                telemetry.z = state.pendingLegacyPosition(3);
                telemetry.yaw = yawValue;
                state.pendingLegacyPosition = [NaN, NaN, NaN];
                state.hasPendingLegacyPosition = false;
                appendTelemetrySample(telemetry);
            else
                state.malformedCount = state.malformedCount + 1;
                state.lastEvent = "Stray yaw: " + line;
                markUiDirty(false);
            end
            return;
        end
        if state.hasPendingLegacyPosition
            state.malformedCount = state.malformedCount + 1;
            state.pendingLegacyPosition = [NaN, NaN, NaN];
            state.hasPendingLegacyPosition = false;
        end
        state.lastEvent = line;
        if contains(line, "等待有效定位数据")
            state.lastStatus = "Connected, waiting";
        elseif ~state.isReplay && ~isempty(state.serialObj)
            state.lastStatus = "Connected (classic)";
        end
        markUiDirty(false);
    end

    function [ok, xyz] = parseLegacyPositionLine(line)
        ok = false;
        xyz = [NaN, NaN, NaN];
        if ~startsWith(line, "(") || ~endsWith(line, ")")
            return;
        end
        parsed = sscanf(char(line), "(%f,%f,%f)");
        if numel(parsed) ~= 3
            return;
        end
        xyz = parsed(:).';
        ok = true;
    end

    function [ok, yawValue] = parseLegacyYawLine(line)
        yawValue = str2double(line);
        ok = ~isnan(yawValue);
    end

    function onMonitorTick(~, ~)
        if ~ishandle(ui.fig)
            return;
        end
        if ~state.uiDirty && ~state.plotDirty
            return;
        end
        refreshUi(false);
    end

    function portName = resolvePortName()
        manualPort = getManualPort();
        if strlength(manualPort) > 0
            portName = manualPort;
            return;
        end
        portName = getSelectedPopupPort();
    end

    function portName = getManualPort()
        portName = upper(string(strtrim(get(ui.portEdit, "String"))));
    end

    function portName = getSelectedPopupPort()
        items = cellstr(get(ui.portPopup, "String"));
        idx = get(ui.portPopup, "Value");
        if isempty(items) || idx < 1 || idx > numel(items)
            portName = "";
            return;
        end
        portName = string(strtrim(items{idx}));
    end

    function refreshUi(forcePlot)
        if nargin < 1
            forcePlot = false;
        end
        updateStatusLamp();
        if forcePlot || state.plotDirty
            updatePlot();
            state.plotDirty = false;
        end
        updateInfoPanel();
        state.uiDirty = false;
    end

    function updateStatusLamp()
        if state.isReplay
            set(ui.statusLamp, "BackgroundColor", [0.18, 0.6, 0.28]);
            set(ui.statusLabel, "String", char(state.lastStatus));
            return;
        end
        if isempty(state.serialObj)
            set(ui.statusLamp, "BackgroundColor", [0.8, 0.2, 0.2]);
            set(ui.statusLabel, "String", "Disconnected");
            return;
        end
        if isnat(state.lastValidClock) || seconds(datetime("now") - state.lastValidClock) > 1
            set(ui.statusLamp, "BackgroundColor", [0.95, 0.72, 0.18]);
            set(ui.statusLabel, "String", "Connected, waiting");
            return;
        end
        set(ui.statusLamp, "BackgroundColor", [0.18, 0.6, 0.28]);
        set(ui.statusLabel, "String", char(state.lastStatus));
    end

    function updateInfoPanel()
        if isnan(state.lastTelemetry.x)
            setInfo("x", "--"); setInfo("y", "--"); setInfo("z", "--"); setInfo("yaw", "--");
            setInfo("mode", "--"); setInfo("stage", "--"); setInfo("valid", "--");
        else
            setInfo("x", sprintf("%.4f", state.lastTelemetry.x));
            setInfo("y", sprintf("%.4f", state.lastTelemetry.y));
            setInfo("z", sprintf("%.4f", state.lastTelemetry.z));
            setInfo("yaw", sprintf("%.4f", state.lastTelemetry.yaw));
            setInfo("mode", char(state.lastTelemetry.mode));
            setInfo("stage", char(state.lastTelemetry.stage));
            setInfo("valid", sprintf("%d", double(state.lastTelemetry.valid)));
        end
        if isnat(state.lastPacketClock)
            setInfo("last_update", "--");
        else
            setInfo("last_update", sprintf("%.1f s ago", max(seconds(datetime("now") - state.lastPacketClock), 0)));
        end
        setInfo("packet_rate", sprintf("%.1f Hz", numel(state.packetTimes)));
        setInfo("status", char(state.lastStatus));
        setInfo("malformed", sprintf("%d", state.malformedCount));
        setInfo("point_count", sprintf("%d", numel(state.trackX)));
        setInfo("last_plot_count", sprintf("%d", state.lastPlotCount));
        if strlength(state.lastEvent) == 0
            setInfo("last_event", "--");
        else
            setInfo("last_event", char(state.lastEvent));
        end
    end

    function setInfo(name, value)
        set(ui.infoValues.(name), "String", value);
    end

    function updatePlot()
        [xLimits, yLimits] = computeAxesLimits();
        set(ui.axes, "XLim", xLimits, "YLim", yLimits);
        if isempty(state.trackX)
            set(ui.historyLine, "XData", nan, "YData", nan, "Visible", "off");
            set(ui.historyPoints, "XData", nan, "YData", nan, "Visible", "off");
            set(ui.currentMarker, "XData", nan, "YData", nan, "Visible", "off");
            set(ui.headingArrow, "XData", nan, "YData", nan, "UData", nan, "VData", nan, "Visible", "off");
            state.lastPlotCount = 0;
            drawnow limitrate nocallbacks;
            return;
        end
        set(ui.historyPoints, "XData", state.trackX, "YData", state.trackY, "Visible", "on");
        if numel(state.trackX) > 1
            set(ui.historyLine, "XData", state.trackX, "YData", state.trackY, "Visible", "on");
        else
            set(ui.historyLine, "XData", nan, "YData", nan, "Visible", "off");
        end
        if ~isnan(state.lastRenderablePose.x)
            set(ui.currentMarker, "XData", state.lastRenderablePose.x, "YData", state.lastRenderablePose.y, "Visible", "on");
            xRange = diff(get(ui.axes, "XLim"));
            yRange = diff(get(ui.axes, "YLim"));
            arrowLength = max([xRange, yRange, 0.5]) * 0.08;
            set(ui.headingArrow, ...
                "XData", state.lastRenderablePose.x, ...
                "YData", state.lastRenderablePose.y, ...
                "UData", cos(state.lastRenderablePose.yaw) * arrowLength, ...
                "VData", sin(state.lastRenderablePose.yaw) * arrowLength, ...
                "Visible", "on");
        else
            set(ui.currentMarker, "XData", nan, "YData", nan, "Visible", "off");
            set(ui.headingArrow, "XData", nan, "YData", nan, "UData", nan, "VData", nan, "Visible", "off");
        end
        state.lastPlotCount = numel(state.trackX);
        drawnow limitrate nocallbacks;
    end

    function [xLimits, yLimits] = computeAxesLimits()
        xLimits = [-state.defaultAxisRange, state.defaultAxisRange];
        yLimits = [-state.defaultAxisRange, state.defaultAxisRange];
        allX = [state.trackX; state.lastRenderablePose.x];
        allY = [state.trackY; state.lastRenderablePose.y];
        allX = allX(~isnan(allX));
        allY = allY(~isnan(allY));
        if isempty(allX) || isempty(allY)
            return;
        end
        xMin = min(allX); xMax = max(allX); yMin = min(allY); yMax = max(allY);
        if xMin >= -state.defaultAxisRange && xMax <= state.defaultAxisRange && ...
                yMin >= -state.defaultAxisRange && yMax <= state.defaultAxisRange
            return;
        end
        span = max([xMax - xMin, yMax - yMin, 0.5]);
        margin = span * 0.1;
        xLimits = [min(-state.defaultAxisRange, xMin - margin), max(state.defaultAxisRange, xMax + margin)];
        yLimits = [min(-state.defaultAxisRange, yMin - margin), max(state.defaultAxisRange, yMax + margin)];
    end

    function onClose(~, ~)
        stopReplay(false);
        disconnectSerial(false);
        if ~isempty(state.monitorTimer)
            try
                stop(state.monitorTimer);
            catch
            end
            try
                delete(state.monitorTimer);
            catch
            end
            state.monitorTimer = [];
        end
        if ~isempty(state.replayTimer)
            try
                stop(state.replayTimer);
            catch
            end
            try
                delete(state.replayTimer);
            catch
            end
            state.replayTimer = [];
        end
        delete(ui.fig);
    end
end
