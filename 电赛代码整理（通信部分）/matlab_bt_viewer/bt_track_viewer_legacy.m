function bt_track_viewer_legacy()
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
updateUiState(true);

state.monitorTimer = timer( ...
    "ExecutionMode", "fixedSpacing", ...
    "Period", 0.10, ...
    "BusyMode", "drop", ...
    "TimerFcn", @onMonitorTick);
start(state.monitorTimer);

    function handles = buildUi()
        fig = uifigure( ...
            "Name", "Bluetooth Track Viewer (Legacy)", ...
            "Position", [100, 100, 1280, 760], ...
            "CloseRequestFcn", @onClose);

        rootGrid = uigridlayout(fig, [2, 2]);
        rootGrid.RowHeight = {64, "1x"};
        rootGrid.ColumnWidth = {"3x", 300};
        rootGrid.Padding = [12, 12, 12, 12];
        rootGrid.RowSpacing = 12;
        rootGrid.ColumnSpacing = 12;

        controlGrid = uigridlayout(rootGrid, [1, 9]);
        controlGrid.Layout.Row = 1;
        controlGrid.Layout.Column = [1, 2];
        controlGrid.ColumnWidth = {40, 140, 90, 90, 80, 90, 90, 90, "1x"};
        controlGrid.RowSpacing = 0;
        controlGrid.ColumnSpacing = 8;
        controlGrid.Padding = [0, 0, 0, 0];

        uilabel(controlGrid, "Text", "COM", "FontWeight", "bold");
        portDropDown = uidropdown(controlGrid, "Items", {'No COM'}, "Value", 'No COM');
        connectButton = uibutton(controlGrid, "Text", "Connect", "ButtonPushedFcn", @onConnect);
        disconnectButton = uibutton(controlGrid, "Text", "Disconnect", "ButtonPushedFcn", @onDisconnect);
        clearButton = uibutton(controlGrid, "Text", "Clear", "ButtonPushedFcn", @onClear);
        saveButton = uibutton(controlGrid, "Text", "Save Log", "ButtonPushedFcn", @onSave);
        replayButton = uibutton(controlGrid, "Text", "Replay", "ButtonPushedFcn", @onReplay);
        statusLamp = uilamp(controlGrid, "Color", [0.8, 0.2, 0.2]);
        statusLabel = uilabel(controlGrid, "Text", "Disconnected", "HorizontalAlignment", "right");

        axesPanel = uipanel(rootGrid, "Title", "Trajectory");
        axesPanel.Layout.Row = 2;
        axesPanel.Layout.Column = 1;
        axesGrid = uigridlayout(axesPanel, [1, 1]);
        axesGrid.Padding = [8, 8, 8, 8];
        uiAxes = uiaxes(axesGrid);
        uiAxes.XGrid = "on";
        uiAxes.YGrid = "on";
        uiAxes.Box = "on";
        title(uiAxes, "X-Y Trajectory");
        xlabel(uiAxes, "X (m)");
        ylabel(uiAxes, "Y (m)");
        hold(uiAxes, "on");
        axis(uiAxes, "equal");
        xlim(uiAxes, [-state.defaultAxisRange, state.defaultAxisRange]);
        ylim(uiAxes, [-state.defaultAxisRange, state.defaultAxisRange]);

        historyLine = plot(uiAxes, nan, nan, "-", ...
            "LineWidth", 2, ...
            "Color", [0.07, 0.34, 0.61], ...
            "Visible", "off");
        historyScatter = plot(uiAxes, nan, nan, "o", ...
            "LineStyle", "none", ...
            "MarkerSize", 6, ...
            "MarkerFaceColor", [0.07, 0.34, 0.61], ...
            "MarkerEdgeColor", [0.07, 0.34, 0.61], ...
            "Visible", "off");
        currentMarker = plot(uiAxes, nan, nan, "o", ...
            "LineStyle", "none", ...
            "MarkerSize", 10, ...
            "MarkerFaceColor", [0.89, 0.33, 0.15], ...
            "MarkerEdgeColor", [0.35, 0.14, 0.05], ...
            "LineWidth", 1.5, ...
            "Visible", "off");
        headingArrow = quiver(uiAxes, nan, nan, nan, nan, 0, ...
            "LineWidth", 2, ...
            "Color", [0.1, 0.55, 0.25], ...
            "MaxHeadSize", 3, ...
            "Visible", "off");

        infoPanel = uipanel(rootGrid, "Title", "Telemetry");
        infoPanel.Layout.Row = 2;
        infoPanel.Layout.Column = 2;
        rightGrid = uigridlayout(infoPanel, [2, 1]);
        rightGrid.RowHeight = {"1x", 220};
        rightGrid.ColumnWidth = {"1x"};
        rightGrid.Padding = [8, 8, 8, 8];
        rightGrid.RowSpacing = 10;

        infoGrid = uigridlayout(rightGrid, [14, 2]);
        infoGrid.Layout.Row = 1;
        infoGrid.Layout.Column = 1;
        infoGrid.ColumnWidth = {100, "1x"};
        infoGrid.RowHeight = repmat({24}, 1, 14);
        infoGrid.Padding = [10, 10, 10, 10];

        commandPanel = uipanel(rightGrid, "Title", "Bluetooth Control");
        commandPanel.Layout.Row = 2;
        commandPanel.Layout.Column = 1;
        commandGrid = uigridlayout(commandPanel, [6, 3]);
        commandGrid.RowHeight = {30, 30, 30, 30, 30, 30};
        commandGrid.ColumnWidth = {"1x", "1x", "1x"};
        commandGrid.Padding = [8, 8, 8, 8];
        commandGrid.RowSpacing = 6;
        commandGrid.ColumnSpacing = 6;

        handles = struct();
        handles.fig = fig;
        handles.portDropDown = portDropDown;
        handles.connectButton = connectButton;
        handles.disconnectButton = disconnectButton;
        handles.clearButton = clearButton;
        handles.saveButton = saveButton;
        handles.replayButton = replayButton;
        handles.statusLamp = statusLamp;
        handles.statusLabel = statusLabel;
        handles.axes = uiAxes;
        handles.historyLine = historyLine;
        handles.historyScatter = historyScatter;
        handles.currentMarker = currentMarker;
        handles.headingArrow = headingArrow;
        handles.commandGrid = commandGrid;

        fields = ["x", "y", "z", "yaw", "mode", "stage", "valid", "last_update", "packet_rate", "status", "malformed", "point_count", "last_plot_count", "last_event"];
        labels = ["X", "Y", "Z", "Yaw", "Mode", "Stage", "Valid", "Last Update", "Packet Rate", "Status", "Malformed", "Point Count", "Last Plot Count", "Last Event"];
        handles.infoValues = struct();

        for idx = 1:numel(fields)
            uilabel(infoGrid, "Text", labels(idx), "FontWeight", "bold");
            if fields(idx) == "last_event"
                valueLabel = uilabel(infoGrid, "Text", "--", "WordWrap", "on");
            else
                valueLabel = uilabel(infoGrid, "Text", "--");
            end
            handles.infoValues.(fields(idx)) = valueLabel;
        end

        addCommandButton(commandGrid, "1", 1, 1, '1');
        addCommandButton(commandGrid, "2", 1, 2, '2');
        addCommandButton(commandGrid, "3", 1, 3, '3');
        addCommandButton(commandGrid, "4", 2, 1, '4');
        addCommandButton(commandGrid, "5", 2, 2, '5');
        addCommandButton(commandGrid, "6", 2, 3, '6');
        addCommandButton(commandGrid, "7", 3, 1, '7');
        addCommandButton(commandGrid, "H", 3, 2, 'H');
        navHintLabel = uilabel(commandGrid, "Text", "to NAV", "HorizontalAlignment", "center");
        navHintLabel.Layout.Row = 3;
        navHintLabel.Layout.Column = 3;
        addCommandButton(commandGrid, "F", 4, 1, 'F');
        addCommandButton(commandGrid, "B", 4, 2, 'B');
        addCommandButton(commandGrid, "S", 4, 3, 'S');
        addCommandButton(commandGrid, "L", 5, 1, 'L');
        addCommandButton(commandGrid, "R", 5, 2, 'R');
        customHintLabel = uilabel(commandGrid, "Text", "single char", "HorizontalAlignment", "center");
        customHintLabel.Layout.Row = 5;
        customHintLabel.Layout.Column = 3;

        customCmdField = uieditfield(commandGrid, "text", "Placeholder", "1/F/H");
        customCmdField.Layout.Row = 6;
        customCmdField.Layout.Column = [1, 2];
        handles.customCmdField = customCmdField;

        customSendButton = uibutton(commandGrid, "Text", "Send", "ButtonPushedFcn", @onSendCustom);
        customSendButton.Layout.Row = 6;
        customSendButton.Layout.Column = 3;
        handles.customSendButton = customSendButton;
    end

    function addCommandButton(parent, labelText, rowIndex, colIndex, commandChar)
        btn = uibutton(parent, "Text", labelText, "ButtonPushedFcn", @(~, ~) sendBluetoothCommand(commandChar));
        btn.Layout.Row = rowIndex;
        btn.Layout.Column = colIndex;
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
        tableOut = table( ...
            'Size', [0, 10], ...
            'VariableTypes', { ...
                'datetime', ...
                'string', ...
                'double', ...
                'string', ...
                'string', ...
                'logical', ...
                'double', ...
                'double', ...
                'double', ...
                'double' ...
            }, ...
            'VariableNames', { ...
                'pc_time', ...
                'robot_id', ...
                'dev_millis', ...
                'mode', ...
                'stage', ...
                'valid', ...
                'x', ...
                'y', ...
                'z', ...
                'yaw' ...
            });
    end

    function telemetry = emptyTelemetry()
        telemetry = struct( ...
            "robot_id", "", ...
            "dev_millis", NaN, ...
            "mode", "", ...
            "stage", "", ...
            "valid", false, ...
            "x", NaN, ...
            "y", NaN, ...
            "z", NaN, ...
            "yaw", NaN);
    end

    function refreshPortList()
        availablePorts = serialportlist("available");
        if isempty(availablePorts)
            ui.portDropDown.Items = {'No COM'};
            ui.portDropDown.Value = 'No COM';
            return;
        end

        ui.portDropDown.Items = cellstr(availablePorts);
        if any(strcmp(ui.portDropDown.Items, ui.portDropDown.Value))
            return;
        end
        ui.portDropDown.Value = ui.portDropDown.Items{1};
    end

    function onConnect(~, ~)
        stopReplay(false);
        refreshPortList();

        portName = string(ui.portDropDown.Value);
        if strlength(portName) == 0 || portName == "No COM"
            uialert(ui.fig, "No Bluetooth COM port is available.", "Connect Error");
            return;
        end

        disconnectSerial(false);
        try
            state.serialObj = serialport(char(portName), 115200, "Timeout", 1);
            configureTerminator(state.serialObj, "LF");
            flush(state.serialObj);
            configureCallback(state.serialObj, "terminator", @onSerialLine);
            state.lastStatus = "Connected: " + portName + " (legacy)";
            state.lastEvent = "Connected " + portName;
            markUiDirty(false);
        catch exc
            state.serialObj = [];
            state.lastStatus = "Connect failed";
            state.lastEvent = "Connect error: " + string(exc.message);
            markUiDirty(false);
            uialert(ui.fig, char(exc.message), "Connect Error");
        end
    end

    function onDisconnect(~, ~)
        stopReplay(false);
        disconnectSerial(true);
    end

    function onSendCustom(~, ~)
        cmdText = string(strtrim(ui.customCmdField.Value));
        if strlength(cmdText) ~= 1
            uialert(ui.fig, "Send supports exactly one character, such as 1, 3, F, or H.", "Command Error");
            return;
        end

        sendBluetoothCommand(char(cmdText));
        ui.customCmdField.Value = "";
    end

    function sendBluetoothCommand(cmdChar)
        if state.isReplay
            uialert(ui.fig, "Command send is disabled during replay.", "Command Error");
            return;
        end

        if isempty(state.serialObj)
            uialert(ui.fig, "Connect the Bluetooth COM port before sending commands.", "Command Error");
            return;
        end

        try
            write(state.serialObj, uint8(cmdChar), "uint8");
            state.lastEvent = "Sent command: " + string(cmdChar);
            state.lastStatus = "Connected (legacy tx/rx)";
            markUiDirty(false);
        catch exc
            state.lastEvent = "Send error: " + string(exc.message);
            markUiDirty(false);
            uialert(ui.fig, char(exc.message), "Command Error");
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
            uialert(ui.fig, "There is no session data to save.", "Save Error");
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
            uialert(ui.fig, "Failed to open the raw log file for writing.", "Save Error");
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

        logPath = fullfile(folderPath, fileName);
        replayLines = string(readlines(logPath));
        replayLines = replayLines(strlength(strtrim(replayLines)) > 0);
        if isempty(replayLines)
            uialert(ui.fig, "The selected log file is empty.", "Replay Error");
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

        state.replayTimer = timer( ...
            "ExecutionMode", "fixedSpacing", ...
            "Period", 0.05, ...
            "BusyMode", "drop", ...
            "TimerFcn", @onReplayTick);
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
        if ~isvalid(ui.fig)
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

        newRow = table( ...
            state.lastPacketClock, ...
            string(telemetry.robot_id), ...
            telemetry.dev_millis, ...
            string(telemetry.mode), ...
            string(telemetry.stage), ...
            telemetry.valid, ...
            telemetry.x, ...
            telemetry.y, ...
            telemetry.z, ...
            telemetry.yaw, ...
            "VariableNames", state.samples.Properties.VariableNames);
        state.samples = [state.samples; newRow];

        if telemetry.valid
            state.lastValidClock = state.lastPacketClock;
            state.lastRenderablePose = telemetry;
            state.trackX(end + 1, 1) = telemetry.x;
            state.trackY(end + 1, 1) = telemetry.y;
            if ~state.isReplay && ~isempty(state.serialObj)
                state.lastStatus = "Connected (legacy)";
            end
        end
        markUiDirty(true);
    end

    function processLegacyLine(line)
        [isPosition, xyzValues] = parseLegacyPositionLine(line);
        if isPosition
            if state.hasPendingLegacyPosition
                state.malformedCount = state.malformedCount + 1;
            end
            state.pendingLegacyPosition = xyzValues;
            state.hasPendingLegacyPosition = true;
            return;
        end

        [isYaw, yawValue] = parseLegacyYawLine(line);
        if isYaw
            if state.hasPendingLegacyPosition
                telemetry = emptyTelemetry();
                telemetry.robot_id = "legacy";
                telemetry.dev_millis = NaN;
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
            state.lastStatus = "Connected (legacy)";
        end
        markUiDirty(false);
    end

    function [ok, xyzValues] = parseLegacyPositionLine(line)
        ok = false;
        xyzValues = [NaN, NaN, NaN];

        if ~startsWith(line, "(") || ~endsWith(line, ")")
            return;
        end

        parsedValues = sscanf(char(line), "(%f,%f,%f)");
        if numel(parsedValues) ~= 3
            return;
        end

        xyzValues = parsedValues(:).';
        ok = true;
    end

    function [ok, yawValue] = parseLegacyYawLine(line)
        yawValue = str2double(line);
        ok = ~isnan(yawValue);
    end

    function onMonitorTick(~, ~)
        if ~isvalid(ui.fig)
            return;
        end
        if ~state.uiDirty && ~state.plotDirty
            return;
        end
        updateUiState(false);
    end

    function updateUiState(forcePlot)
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
            ui.statusLamp.Color = [0.18, 0.6, 0.28];
            ui.statusLabel.Text = state.lastStatus;
            return;
        end

        if isempty(state.serialObj)
            ui.statusLamp.Color = [0.8, 0.2, 0.2];
            ui.statusLabel.Text = "Disconnected";
            return;
        end

        if isnat(state.lastValidClock) || seconds(datetime("now") - state.lastValidClock) > 1
            ui.statusLamp.Color = [0.95, 0.72, 0.18];
            ui.statusLabel.Text = "Connected, waiting";
            return;
        end

        ui.statusLamp.Color = [0.18, 0.6, 0.28];
        ui.statusLabel.Text = state.lastStatus;
    end

    function updateInfoPanel()
        if isnan(state.lastTelemetry.x)
            ui.infoValues.x.Text = "--";
            ui.infoValues.y.Text = "--";
            ui.infoValues.z.Text = "--";
            ui.infoValues.yaw.Text = "--";
            ui.infoValues.mode.Text = "--";
            ui.infoValues.stage.Text = "--";
            ui.infoValues.valid.Text = "--";
        else
            ui.infoValues.x.Text = sprintf("%.4f", state.lastTelemetry.x);
            ui.infoValues.y.Text = sprintf("%.4f", state.lastTelemetry.y);
            ui.infoValues.z.Text = sprintf("%.4f", state.lastTelemetry.z);
            ui.infoValues.yaw.Text = sprintf("%.4f", state.lastTelemetry.yaw);
            ui.infoValues.mode.Text = string(state.lastTelemetry.mode);
            ui.infoValues.stage.Text = string(state.lastTelemetry.stage);
            ui.infoValues.valid.Text = string(double(state.lastTelemetry.valid));
        end

        if isnat(state.lastPacketClock)
            ui.infoValues.last_update.Text = "--";
        else
            ageSeconds = seconds(datetime("now") - state.lastPacketClock);
            ui.infoValues.last_update.Text = sprintf("%.1f s ago", max(ageSeconds, 0));
        end

        ui.infoValues.packet_rate.Text = sprintf("%.1f Hz", numel(state.packetTimes));
        ui.infoValues.status.Text = state.lastStatus;
        ui.infoValues.malformed.Text = sprintf("%d", state.malformedCount);
        ui.infoValues.point_count.Text = sprintf("%d", numel(state.trackX));
        ui.infoValues.last_plot_count.Text = sprintf("%d", state.lastPlotCount);
        if strlength(state.lastEvent) == 0
            ui.infoValues.last_event.Text = "--";
        else
            ui.infoValues.last_event.Text = state.lastEvent;
        end
    end

    function updatePlot()
        [xLimits, yLimits] = computeAxesLimits();
        ui.axes.XLim = xLimits;
        ui.axes.YLim = yLimits;

        if isempty(state.trackX)
            ui.historyLine.XData = nan;
            ui.historyLine.YData = nan;
            ui.historyLine.Visible = "off";
            ui.historyScatter.XData = nan;
            ui.historyScatter.YData = nan;
            ui.historyScatter.Visible = "off";
            ui.currentMarker.XData = nan;
            ui.currentMarker.YData = nan;
            ui.currentMarker.Visible = "off";
            ui.headingArrow.XData = nan;
            ui.headingArrow.YData = nan;
            ui.headingArrow.UData = nan;
            ui.headingArrow.VData = nan;
            ui.headingArrow.Visible = "off";
            state.lastPlotCount = 0;
            drawnow limitrate nocallbacks;
            return;
        end

        ui.historyScatter.XData = state.trackX;
        ui.historyScatter.YData = state.trackY;
        ui.historyScatter.Visible = "on";

        if numel(state.trackX) > 1
            ui.historyLine.XData = state.trackX;
            ui.historyLine.YData = state.trackY;
            ui.historyLine.Visible = "on";
        else
            ui.historyLine.XData = nan;
            ui.historyLine.YData = nan;
            ui.historyLine.Visible = "off";
        end

        if ~isnan(state.lastRenderablePose.x)
            ui.currentMarker.XData = state.lastRenderablePose.x;
            ui.currentMarker.YData = state.lastRenderablePose.y;
            ui.currentMarker.Visible = "on";

            xRange = diff(ui.axes.XLim);
            yRange = diff(ui.axes.YLim);
            arrowLength = max([xRange, yRange, 0.5]) * 0.08;
            ui.headingArrow.XData = state.lastRenderablePose.x;
            ui.headingArrow.YData = state.lastRenderablePose.y;
            ui.headingArrow.UData = cos(state.lastRenderablePose.yaw) * arrowLength;
            ui.headingArrow.VData = sin(state.lastRenderablePose.yaw) * arrowLength;
            ui.headingArrow.Visible = "on";
        else
            ui.currentMarker.XData = nan;
            ui.currentMarker.YData = nan;
            ui.currentMarker.Visible = "off";
            ui.headingArrow.XData = nan;
            ui.headingArrow.YData = nan;
            ui.headingArrow.UData = nan;
            ui.headingArrow.VData = nan;
            ui.headingArrow.Visible = "off";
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

        xMin = min(allX);
        xMax = max(allX);
        yMin = min(allY);
        yMax = max(allY);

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

        delete(ui.fig);
    end
end
