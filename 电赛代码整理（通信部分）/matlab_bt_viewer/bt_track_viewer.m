function bt_track_viewer()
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

ui = buildUi();
refreshPortList();
updateUiState();

state.monitorTimer = timer( ...
    "ExecutionMode", "fixedSpacing", ...
    "Period", 0.25, ...
    "BusyMode", "drop", ...
    "TimerFcn", @onMonitorTick);
start(state.monitorTimer);

    function handles = buildUi()
        fig = uifigure( ...
            "Name", "Bluetooth Track Viewer", ...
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
        xlim(uiAxes, [-1, 1]);
        ylim(uiAxes, [-1, 1]);

        trackLine = plot(uiAxes, nan, nan, "-", "LineWidth", 2, "Color", [0.07, 0.34, 0.61]);
        currentMarker = plot(uiAxes, nan, nan, "o", ...
            "MarkerSize", 9, ...
            "MarkerFaceColor", [0.89, 0.33, 0.15], ...
            "MarkerEdgeColor", [0.35, 0.14, 0.05]);
        headingArrow = quiver(uiAxes, nan, nan, nan, nan, 0, ...
            "LineWidth", 2, ...
            "Color", [0.1, 0.55, 0.25], ...
            "MaxHeadSize", 3);

        infoPanel = uipanel(rootGrid, "Title", "Telemetry");
        infoPanel.Layout.Row = 2;
        infoPanel.Layout.Column = 2;
        infoGrid = uigridlayout(infoPanel, [12, 2]);
        infoGrid.ColumnWidth = {100, "1x"};
        infoGrid.RowHeight = repmat({24}, 1, 12);
        infoGrid.Padding = [10, 10, 10, 10];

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
        handles.trackLine = trackLine;
        handles.currentMarker = currentMarker;
        handles.headingArrow = headingArrow;

        fields = ["x", "y", "z", "yaw", "mode", "stage", "valid", "last_update", "packet_rate", "status", "malformed", "last_event"];
        labels = ["X", "Y", "Z", "Yaw", "Mode", "Stage", "Valid", "Last Update", "Packet Rate", "Status", "Malformed", "Last Event"];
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
            state.lastStatus = "Connected: " + portName;
            state.lastEvent = "Connected " + portName;
            updateUiState();
        catch exc
            state.serialObj = [];
            state.lastStatus = "Connect failed";
            state.lastEvent = "Connect error: " + string(exc.message);
            updateUiState();
            uialert(ui.fig, char(exc.message), "Connect Error");
        end
    end

    function onDisconnect(~, ~)
        stopReplay(false);
        disconnectSerial(true);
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
            updateUiState();
        end
    end

    function onClear(~, ~)
        clearSessionData();
        state.lastEvent = "Session cleared";
        updateUiState();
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
        updateUiState();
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
        updateUiState();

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
            updateUiState();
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
            updateUiState();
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
            updateUiState();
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

        if startsWith(line, "@T,")
            [ok, telemetry] = parseTelemetryLine(line);
            if ~ok
                state.malformedCount = state.malformedCount + 1;
                updateUiState();
                return;
            end

            appendTelemetrySample(telemetry);
            updateUiState();
            return;
        end

        if startsWith(line, "@E,")
            [ok, eventCode, eventText] = parseEventLine(line);
            if ~ok
                state.malformedCount = state.malformedCount + 1;
                updateUiState();
                return;
            end

            state.lastEvent = eventCode + ": " + eventText;
            updateUiState();
            return;
        end

        state.malformedCount = state.malformedCount + 1;
        updateUiState();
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
        end
    end

    function [ok, telemetry] = parseTelemetryLine(line)
        ok = false;
        telemetry = emptyTelemetry();

        parts = split(line, ",");
        if numel(parts) ~= 10
            return;
        end

        devMillis = str2double(parts(3));
        validFlag = str2double(parts(6));
        numericValues = str2double(parts(7:10));

        if any(isnan([devMillis, validFlag, numericValues]))
            return;
        end
        if ~(validFlag == 0 || validFlag == 1)
            return;
        end

        telemetry.robot_id = char(parts(2));
        telemetry.dev_millis = devMillis;
        telemetry.mode = char(parts(4));
        telemetry.stage = char(parts(5));
        telemetry.valid = logical(validFlag);
        telemetry.x = numericValues(1);
        telemetry.y = numericValues(2);
        telemetry.z = numericValues(3);
        telemetry.yaw = numericValues(4);
        ok = true;
    end

    function [ok, eventCode, eventText] = parseEventLine(line)
        ok = false;
        eventCode = "";
        eventText = "";

        parts = split(line, ",");
        if numel(parts) < 5
            return;
        end

        if isnan(str2double(parts(3)))
            return;
        end

        eventCode = string(parts(4));
        eventText = strjoin(parts(5:end), ",");
        ok = true;
    end

    function onMonitorTick(~, ~)
        if ~isvalid(ui.fig)
            return;
        end
        updateUiState();
    end

    function updateUiState()
        updateStatusLamp();
        updateInfoPanel();
        updatePlot();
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
        if strlength(state.lastEvent) == 0
            ui.infoValues.last_event.Text = "--";
        else
            ui.infoValues.last_event.Text = state.lastEvent;
        end
    end

    function updatePlot()
        ui.trackLine.XData = state.trackX;
        ui.trackLine.YData = state.trackY;

        if isnan(state.lastRenderablePose.x)
            ui.currentMarker.XData = nan;
            ui.currentMarker.YData = nan;
            ui.headingArrow.XData = nan;
            ui.headingArrow.YData = nan;
            ui.headingArrow.UData = nan;
            ui.headingArrow.VData = nan;
            xlim(ui.axes, [-1, 1]);
            ylim(ui.axes, [-1, 1]);
            return;
        end

        ui.currentMarker.XData = state.lastRenderablePose.x;
        ui.currentMarker.YData = state.lastRenderablePose.y;

        updateAxesLimits();

        xRange = diff(ui.axes.XLim);
        yRange = diff(ui.axes.YLim);
        arrowLength = max([xRange, yRange, 0.5]) * 0.08;
        ui.headingArrow.XData = state.lastRenderablePose.x;
        ui.headingArrow.YData = state.lastRenderablePose.y;
        ui.headingArrow.UData = cos(state.lastRenderablePose.yaw) * arrowLength;
        ui.headingArrow.VData = sin(state.lastRenderablePose.yaw) * arrowLength;
    end

    function updateAxesLimits()
        allX = [state.trackX; state.lastRenderablePose.x];
        allY = [state.trackY; state.lastRenderablePose.y];
        xMin = min(allX);
        xMax = max(allX);
        yMin = min(allY);
        yMax = max(allY);

        xSpan = max(xMax - xMin, 0.5);
        ySpan = max(yMax - yMin, 0.5);
        margin = max([xSpan, ySpan]) * 0.1;

        xlim(ui.axes, [xMin - margin, xMax + margin]);
        ylim(ui.axes, [yMin - margin, yMax + margin]);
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
