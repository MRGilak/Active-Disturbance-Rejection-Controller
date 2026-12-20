classdef ADRC_app < matlab.apps.AppBase
    %ADRC_APP Interactive, real-time simulation of an ADRC control loop.
    %   Run ADRC_app, press Run, and change the tuning, reference, saturation
    %   or disturbance while the plots are moving. The simulation itself is
    %   adrc.Simulator; this file only contains the user interface.
    %
    %   The app can also be driven from code:
    %       app = ADRC_app;
    %       app.setValue('Tsettle', 0.5);
    %       app.finish();
    %       y = app.Sim.get('y');

    properties (SetAccess = private)
        UIFigure        matlab.ui.Figure
        Sim             % adrc.Simulator of the current run
        Held            % adrc.Simulator kept for comparison, or []
        isRunning = false
    end

    properties (Access = private)
        C = struct()            % Input controls by setting name
        Rows = struct()         % Grid, row number and label by setting name
        RunButton
        ResetButton
        HoldButton
        SpeedDropDown
        WindowDropDown
        ColumnsDropDown
        PlantLabel
        TuningLabel
        StatusLabel
        Progress                % Progress line in the header
        Tiles = struct()        % Metric value labels
        Live = struct()         % Graphics of the live view
        PlotGrid
        Plots = {}              % One struct per plot card
        Timer
        LastTick
        StepDebt = 0            % Fraction of a step left over from the last tick
        TickCount = 0
        isDark = false
        isLoading = false       % True while several controls are being set
    end

    properties (Constant, Access = private)
        % Signal name, legend label, preferred colour slot (0 = gray), line style
        SignalInfo = {
            'r',     'Reference r',              0, '--'
            'rf',    'Filtered reference (TD)',  7, '-'
            'rd',    'Reference rate (TD)',      4, '-'
            'y',     'Output y',                 1, '-'
            'ym',    'Measured output',          5, '-'
            'yhat',  'Estimated output',         2, '--'
            'dy',    'Output rate',              1, '-'
            'dyhat', 'Estimated output rate',    2, '--'
            'e',     'Tracking error r - y',     1, '-'
            'eo',    'Estimation error',         2, '-'
            'u',     'Controller output u',      3, '-'
            'ua',    'Applied to plant',         4, '--'
            'd',     'Input disturbance',        6, '-'
            'f',     'True total disturbance',   1, '-'
            'fhat',  'Estimated disturbance',    2, '--'}

        % Plot name and the signals it shows
        PlotTypes = {
            'Output',                  {'y', 'r', 'yhat'}
            'Control input',           {'u', 'ua'}
            'Total disturbance',       {'f', 'fhat'}
            'Tracking error',          {'e'}
            'Estimation error',        {'eo'}
            'Output rate',             {'dy', 'dyhat'}
            'Tracking differentiator', {'r', 'rf', 'rd'}
            'Input disturbance',       {'d'}
            'Measurement',             {'ym', 'y'}
            'Phase portrait',          {'y', 'dy'}
            'Custom...',               {'y', 'u'}}

        DefaultPlots = {'Output', 'Control input', 'Total disturbance', 'Tracking error'}

        % Name, numerator, denominator, Tsettle, delay
        Presets = {
            'Overdamped second order',    '1.6',  '1 7.3 2.1',  1,   0
            'First-order lag',            '1',    '1 2',        1,   0
            'Double integrator',          '1',    '1 0 0',      1,   0
            'Lightly damped oscillator',  '4',    '1 0.2 4',    1,   0
            'Unstable second order',      '1',    '1 0 -1',     1,   0
            'DC motor position',          '10',   '1 5 0',      0.8, 0
            'Third-order lag',            '1',    '1 3 3 1',    2,   0
            'First-order lag with delay', '1',    '1 2',        1.5, 0.1}

        % TD method, parameter names, default values
        TDInfo = {
            'none',  {}, []
            'euler', {'a'}, 0.9
            'tod',   {'r'}, 10
            'ld',    {'lambda'}, 1
            'red',   {'lambda1', 'lambda2'}, [1 1]
            'intd',  {'alpha', 'beta', 'gamma', 'r'}, [0 1 1.5 3]}

        % Metric name, title, format
        TileInfo = {
            'riseTime',     'Rise time',       '%.3g s'
            'overshoot',    'Overshoot',       '%.1f %%'
            'settlingTime', 'Settling (2%)',   '%.3g s'
            'IAE',          'IAE',             '%.3g'
            'ITAE',         'ITAE',            '%.3g'
            'uPeak',        'Peak |u|',        '%.3g'
            'uTV',          'Total variation u', '%.3g'}

        Period = 0.04           % Display refresh period (s)
        MaxPoints = 1500        % Points per line while the simulation is moving
    end

    %% Public interface
    methods (Access = public)

        function app = ADRC_app()
            app.createFigure();
            registerApp(app, app.UIFigure);
            app.Timer = timer('ExecutionMode', 'fixedSpacing', 'Period', app.Period, ...
                'BusyMode', 'drop', 'Name', 'ADRC_app', 'TimerFcn', @(~, ~) app.tick());
            app.setPlots(app.DefaultPlots);
            app.reset();
            app.UIFigure.Visible = 'on';
            drawnow                 % Finish the slow first rendering before any run
            if nargout == 0
                clear app
            end
        end

        function delete(app)
            if ~isempty(app.Timer) && isvalid(app.Timer)
                stop(app.Timer);
                delete(app.Timer);
            end
            delete(app.UIFigure);
        end

        function run(app)
            %RUN Start or continue the simulation in real time.
            if ~app.prepareRun()
                return
            end
            app.isRunning = true;
            app.StepDebt = 0;
            app.LastTick = tic;
            app.refreshControls();
            if strcmp(app.Timer.Running, 'off')
                start(app.Timer);
            end
        end

        function pause(app)
            %PAUSE Stop advancing; run continues from the same point.
            app.isRunning = false;
            stop(app.Timer);
            app.refreshControls();
            app.redraw(true);
        end

        function finish(app)
            %FINISH Simulate the rest of the run immediately.
            if app.prepareRun()
                app.Sim.advance(inf);
                app.pause();
            end
        end

        function ok = reset(app)
            %RESET Go back to time zero using the current settings.
            ok = false;
            if app.isRunning
                app.pause();
            end
            try
                app.Sim = adrc.Simulator(app.readConfig());
            catch err
                app.showStatus(err.message, true);
                return
            end
            ok = true;
            app.ResetButton.Text = 'Reset';
            app.resetLiveView();
            app.refreshControls();
            app.refreshInfo();
            app.redraw(true);
        end

        function setValue(app, name, value)
            %SETVALUE Change one setting by name, as if it was edited in the app.
            app.C.(name).Value = value;
            app.settingChanged(name);
        end

        function names = plotNames(app)
            %PLOTNAMES Names of the plots currently shown.
            names = cellfun(@(p) p.type, app.Plots, 'UniformOutput', false);
        end

        function addPlot(app, type, signals)
            %ADDPLOT Add a plot by name, or 'Custom...' with a list of signals.
            if nargin < 3
                signals = app.defaultSignals(type);
            end
            app.Plots{end + 1} = struct('type', type, 'signals', {signals});
            app.buildPlots();
        end

        function removePlot(app, index)
            %REMOVEPLOT Remove the plot at the given position.
            delete(app.Plots{index}.card);
            app.Plots(index) = [];
            app.buildPlots();
        end

        function setPlots(app, types)
            %SETPLOTS Replace all plots.
            app.clearPlots();
            for i = 1:numel(types)
                app.Plots{i} = struct('type', types{i}, 'signals', {app.defaultSignals(types{i})});
            end
            app.buildPlots();
        end

        function holdRun(app)
            %HOLDRUN Keep this run in the background, or drop the one kept.
            if ~isempty(app.Held)
                app.Held = [];
                app.refreshControls();
                app.redraw(true);
            elseif app.Sim.k > 1
                % Start a fresh run so that the held one no longer changes
                held = app.Sim;
                if app.reset()
                    app.Held = held;
                    app.refreshControls();
                    app.redraw(true);
                end
            end
        end

        function saveConfig(app, file)
            %SAVECONFIG Write all settings and the plot layout to a JSON file.
            s.settings = struct();
            for name = fieldnames(app.C)'
                s.settings.(name{1}) = app.C.(name{1}).Value;
            end
            s.plots = cellfun(@(p) struct('type', p.type, 'signals', {p.signals}), ...
                app.Plots, 'UniformOutput', false);
            fid = fopen(file, 'w', 'n', 'UTF-8');
            assert(fid > 0, 'Cannot write %s', file);
            cleanup = onCleanup(@() fclose(fid));
            fwrite(fid, jsonencode(s, 'PrettyPrint', true), 'char');
        end

        function loadConfig(app, file)
            %LOADCONFIG Restore settings and plots written by saveConfig.
            s = jsondecode(fileread(file));
            assert(isstruct(s) && isfield(s, 'settings') && isfield(s, 'plots'), ...
                '%s is not an ADRC app configuration.', file);
            app.isLoading = true;
            done = onCleanup(@() app.stopLoading());
            % The TD method sets default parameters, so it has to come first
            names = fieldnames(s.settings)';
            isTD = strcmp(names, 'tdMethod');
            for name = [names(isTD), names(~isTD)]
                if isfield(app.C, name{1})
                    app.C.(name{1}).Value = s.settings.(name{1});
                    if strcmp(name{1}, 'tdMethod')
                        app.applyTDDefaults();
                    end
                end
            end
            app.clearPlots();
            plots = s.plots;
            if ~iscell(plots)
                plots = num2cell(plots);
            end
            for i = 1:numel(plots)
                app.Plots{i} = struct('type', plots{i}.type, ...
                    'signals', {reshape(cellstr(plots{i}.signals), 1, [])});
            end
            clear done
            app.buildPlots();
            app.refreshRows();
            app.reset();
        end

        function saveImage(app, file)
            %SAVEIMAGE Save a picture of the window as PNG or PDF.
            if app.isRunning
                app.pause();        % exportapp can hang while the window is animating
            end
            exportapp(app.UIFigure, file);
        end

        function setDark(app, dark)
            %SETDARK Switch between the dark and light theme (R2025a or later).
            app.isDark = dark;
            app.applyTheme(app.UIFigure);
            app.buildPlots(true);
            app.styleLiveView();
        end
    end

    %% Simulation and display updates
    methods (Access = private)

        function ok = prepareRun(app)
            % Start over if there is nothing left to continue
            ok = true;
            if app.Sim.isDone() || app.Sim.k == 0
                ok = app.reset();
            end
        end

        function tick(app)
            if ~isvalid(app) || ~app.isRunning
                return
            end
            try
                % After a long interruption, continue rather than jump ahead
                elapsed = min(toc(app.LastTick), 0.25);
                app.LastTick = tic;
                steps = app.StepDebt + elapsed * app.SpeedDropDown.Value / app.Sim.cfg.dt;
                if isfinite(steps)
                    app.StepDebt = steps - floor(steps);
                    steps = floor(steps);
                end
                % Leave time for drawing: if the requested speed is too high,
                % the simulation runs as fast as it can instead of freezing.
                budget = tic;
                while steps > 0 && ~app.Sim.isDone() && toc(budget) < 0.05
                    app.Sim.advance(min(steps, 200));
                    steps = steps - 200;
                end
                if app.Sim.isDone()
                    app.pause();
                else
                    app.redraw(false);
                end
            catch err
                if isvalid(app) && isvalid(app.UIFigure)
                    app.isRunning = false;
                    stop(app.Timer);
                    app.refreshControls();
                    app.showStatus(err.message, true);
                end
            end
        end

        function redraw(app, full)
            % Update everything that shows simulation data
            s = app.Sim;
            if isempty(s)
                return
            end
            tNow = (max(s.k, 1) - 1) * s.cfg.dt;
            span = app.WindowDropDown.Value;
            if isinf(span)
                tLim = [0, s.cfg.T];
            else
                tLim = max(0, tNow - span) + [0, span];
            end
            for i = 1:numel(app.Plots)
                app.drawPlot(app.Plots{i}, tLim, full);
            end
            app.Progress.XData = [0, tNow / s.cfg.T];
            app.drawLiveView();
            app.TickCount = app.TickCount + 1;
            if full || mod(app.TickCount, 6) == 0
                app.drawMetrics();
            end

            if app.isRunning
                app.showStatus(sprintf('Running   t = %.2f s of %g s', tNow, s.cfg.T));
            elseif s.diverged
                app.showStatus(sprintf(['The output diverged at t = %.2f s. Try a b0 closer to ' ...
                    'the plant gain, a longer Tsettle, or wider actuator limits.'], tNow), true);
            elseif s.isDone()
                app.showStatus(sprintf('Finished   t = %g s', s.cfg.T));
            elseif s.k > 0
                app.showStatus(sprintf('Paused   t = %.2f s of %g s', tNow, s.cfg.T));
            else
                app.showStatus(['Ready. Settings marked with ' char(8226) ...
                    ' can be changed while the simulation is running.']);
            end
            if app.UIFigure.Visible     % Not while the window is being built
                drawnow limitrate
            end
        end

        function idx = visibleSamples(app, s, tLim, full)
            % Samples to draw. The stride is a power of two and samples stay on
            % fixed multiples of it, so lines do not shimmer as they grow.
            first = floor(tLim(1) / s.cfg.dt) + 1;
            last = min(s.k, ceil(tLim(2) / s.cfg.dt) + 1);
            limit = app.MaxPoints;
            if full
                limit = 20000;
            end
            stride = 2^max(0, ceil(log2(max(1, last - first + 1) / limit)));
            first = floor((first - 1) / stride) * stride + 1;
            idx = first:stride:last;
            if ~isempty(idx) && idx(end) ~= last
                idx(end + 1) = last;
            end
        end

        function drawPlot(app, p, tLim, full)
            isPhase = strcmp(p.type, 'Phase portrait');
            runs = {app.Sim, p.lines; app.Held, p.ghosts};
            xRange = [inf -inf];
            yRange = [inf -inf];
            for j = 1:2
                [s, lines] = runs{j, :};
                if isempty(s)
                    set(lines, 'XData', nan, 'YData', nan);
                    continue
                end
                idx = app.visibleSamples(s, tLim, full);
                if isPhase
                    x = s.get('y', idx);
                    y = s.get('dy', idx);
                    set(lines, 'XData', x, 'YData', y);
                    xRange = [min([xRange(1); x]), max([xRange(2); x])];
                    yRange = [min([yRange(1); y]), max([yRange(2); y])];
                    continue
                end
                t = s.time(idx);
                for i = 1:numel(lines)
                    y = s.get(p.signals{i}, idx);
                    set(lines(i), 'XData', t, 'YData', y);
                    yRange = [min([yRange(1); y]), max([yRange(2); y])];
                end
            end
            app.fitAxis(p.axes, 'YLim', yRange, full);
            if isPhase
                last = max(1, app.Sim.k);
                set(p.marker, 'XData', app.Sim.get('y', last), 'YData', app.Sim.get('dy', last));
                app.fitAxis(p.axes, 'XLim', xRange, full);
            elseif ~isequal(p.axes.XLim, tLim)
                p.axes.XLim = tLim;
            end
        end

        function fitAxis(~, ax, property, range, tight)
            % Axis limits are set here because automatic limits force a slow
            % layout on every frame. While moving, they only grow, with room to
            % spare; "tight" fits them to the data.
            if ~all(isfinite(range))
                return
            end
            limits = ax.(property);
            if ~tight && range(1) >= limits(1) && range(2) <= limits(2)
                return
            end
            pad = 0.08 * diff(range);
            if pad <= 1e-9 * max(abs(range))
                pad = 0.1 * max(abs(range));
            end
            if pad == 0
                pad = 0.1;
            end
            new = range + pad * [-1 1];
            if ~tight
                room = 0.25 * diff(range);
                if range(1) < limits(1)
                    new(1) = range(1) - room;
                end
                if range(2) > limits(2)
                    new(2) = range(2) + room;
                end
            end
            ax.(property) = new;
        end

        function drawMetrics(app)
            m = app.Sim.metrics();
            for i = 1:size(app.TileInfo, 1)
                [name, ~, format] = app.TileInfo{i, :};
                app.Tiles.(name).Text = app.metricText(m.(name), format);
                app.Tiles.([name 'Held']).Text = '';
                if ~isempty(app.Held)
                    held = app.Held.metrics();
                    app.Tiles.([name 'Held']).Text = ['held: ' app.metricText(held.(name), format)];
                end
            end
        end

        function text = metricText(~, value, format)
            text = char(8212);
            if isfinite(value)
                text = sprintf(format, value);
            end
        end

        function drawLiveView(app)
            s = app.Sim;
            v = app.Live;
            y = 0; r = 0; yhat = 0; u = 0;
            if s.k > 0
                y = s.get('y', s.k);
                r = s.get('r', s.k);
                yhat = s.get('yhat', s.k);
                u = s.get('ua', s.k);
            end
            % Grow the visible range when something is about to leave it
            lo = min([y, r, yhat]);
            hi = max([y, r, yhat]);
            margin = 0.05 * diff(v.range);
            if isfinite(hi - lo) && (lo < v.range(1) + margin || hi > v.range(2) - margin)
                pad = 0.25 * (max(hi, v.range(2)) - min(lo, v.range(1)));
                if lo < v.range(1) + margin
                    v.range(1) = lo - pad;
                end
                if hi > v.range(2) - margin
                    v.range(2) = hi + pad;
                end
                v.axes.XLim = v.range;
            end
            width = diff(v.range);
            v.uMax = max(v.uMax, abs(u));
            v.block.XData = y + 0.02 * width * [-1 1 1 -1];
            v.ref.XData = [r r];
            v.refText.Position(1) = r;
            v.est.XData = yhat;
            v.force.XData = y + [0, 0.12 * width * u / max(v.uMax, eps)];
            app.Live = v;
        end

        function resetLiveView(app)
            c = app.Sim.cfg;
            reach = abs(c.refAmp);
            if reach == 0
                reach = 1;
            end
            app.Live.range = 1.4 * reach * [-1 1];
            if strcmp(c.refType, 'Step') && c.refAmp ~= 0
                app.Live.range = sort(c.refAmp * [-0.25, 1.4]);
            end
            app.Live.uMax = 0;
            app.Live.axes.XLim = app.Live.range;
        end

        function showStatus(app, text, isProblem)
            app.StatusLabel.Text = text;
            app.StatusLabel.FontWeight = 'normal';
            if nargin > 2 && isProblem
                app.StatusLabel.Text = [char(9888) '  ' text];
                app.StatusLabel.FontWeight = 'bold';
            end
        end
    end

    %% Settings
    methods (Access = private)

        function cfg = readConfig(app)
            c = app.C;
            cfg = adrc.Simulator.defaultConfig();
            for name = {'plantDelay', 'Tsettle', 'kob', 'b0', 'numObservers', 'order', ...
                        'refType', 'refAmp', 'refFreq', 'refStart', 'distType', 'distAmp', ...
                        'distFreq', 'distStart', 'noiseStd', 'dt', 'T'}
                cfg.(name{1}) = c.(name{1}).Value;
            end
            cfg.num = app.parseCoefficients(c.num.Value);
            cfg.den = app.parseCoefficients(c.den.Value);
            cfg.dT = c.dTctrl.Value;
            cfg.refPhase = deg2rad(c.refPhase.Value);
            cfg.ctrlDelay = cfg.plantDelay;
            if ~c.delayKnown.Value
                cfg.ctrlDelay = c.ctrlDelay.Value;
            end
            if c.uMinOn.Value
                cfg.uMin = c.uMin.Value;
            end
            if c.uMaxOn.Value
                cfg.uMax = c.uMax.Value;
            end
            cfg.tdMethod = c.tdMethod.Value;
            for i = 1:app.countTDParameters()
                cfg.tdParams{i} = c.(sprintf('td%d', i)).Value;
            end
            adrc.Simulator.validate(cfg);
        end

        function settingChanged(app, name)
            if app.isLoading
                return
            end
            switch name
                case 'preset'
                    app.applyPreset();
                case 'tdMethod'
                    app.applyTDDefaults();
            end
            app.refreshRows();
            app.refreshInfo();
            if app.Sim.k == 0
                app.reset();
                return
            end
            try
                cfg = app.readConfig();
                if app.Sim.isDone()
                    % Keep the finished run on screen until the next one starts
                    app.showStatus('Press Run or Finish to simulate with the new settings.');
                    return
                end
                pending = app.Sim.update(cfg);
            catch err
                app.showStatus(err.message, true);
                return
            end
            if isempty(pending)
                app.ResetButton.Text = 'Reset';
            else
                app.ResetButton.Text = 'Reset to apply';
                if ~app.isRunning
                    app.showStatus('This setting needs a new run. Press Reset to apply it.');
                end
            end
        end

        function applyPreset(app)
            i = strcmp(app.C.preset.Value, app.Presets(:, 1));
            if ~any(i)
                return
            end
            [~, num, den, Tsettle, delay] = app.Presets{i, :};
            app.C.num.Value = num;
            app.C.den.Value = den;
            app.C.Tsettle.Value = Tsettle;
            app.C.plantDelay.Value = delay;
            app.C.delayKnown.Value = true;
            app.C.order.Value = 0;
            app.matchGain();
        end

        function n = countTDParameters(app)
            n = numel(app.TDInfo{strcmp(app.C.tdMethod.Value, app.TDInfo(:, 1)), 2});
        end

        function applyTDDefaults(app)
            [~, names, values] = app.TDInfo{strcmp(app.C.tdMethod.Value, app.TDInfo(:, 1)), :};
            for i = 1:numel(names)
                field = sprintf('td%d', i);
                app.C.(field).Value = values(i);
                app.Rows.(field).label.Text = names{i};
            end
        end

        function matchGain(app)
            try
                num = adrc.Simulator.normalizePlant( ...
                    app.parseCoefficients(app.C.num.Value), app.parseCoefficients(app.C.den.Value));
                app.C.b0.Value = num(1);
            catch err
                app.showStatus(err.message, true);
            end
        end

        function values = parseCoefficients(~, text)
            % Anything that is not a number becomes NaN, which validation rejects
            values = str2double(strsplit(strtrim(regexprep(text, '[\[\],;]', ' '))));
        end

        function stopLoading(app)
            app.isLoading = false;
        end

        function refreshRows(app)
            % Show only the inputs that apply to the current choices
            c = app.C;
            isPeriodic = @(type) any(strcmp(type, {'Sine', 'Square', 'Sawtooth'}));
            hasDisturbance = ~strcmp(c.distType.Value, 'None');
            app.showRow('ctrlDelay', ~c.delayKnown.Value);
            app.showRow('refFreq', isPeriodic(c.refType.Value));
            app.showRow('refPhase', isPeriodic(c.refType.Value));
            app.showRow('distAmp', hasDisturbance);
            app.showRow('distStart', hasDisturbance);
            app.showRow('distFreq', isPeriodic(c.distType.Value));
            for i = 1:4
                app.showRow(sprintf('td%d', i), i <= app.countTDParameters());
            end
            app.showRow('uMax', c.uMaxOn.Value);
            app.showRow('uMin', c.uMinOn.Value);
            for name = {'Tsettle', 'kob'}
                slider = app.Rows.(name{1}).slider;
                slider.Value = min(max(c.(name{1}).Value, slider.Limits(1)), slider.Limits(2));
            end
        end

        function showRow(app, name, visible)
            row = app.Rows.(name);
            row.grid.RowHeight{row.index} = 24 * visible;
            row.label.Visible = visible;
            app.C.(name).Visible = visible;
        end

        function refreshInfo(app)
            % The transfer function and the values derived from the tuning
            try
                cfg = app.readConfig();
            catch err
                app.PlantLabel.Text = '';
                app.showStatus(err.message, true);
                return
            end
            app.PlantLabel.Text = ['$$G(s)=\frac{' app.polynomial(cfg.num) '}{' ...
                app.polynomial(cfg.den) '}$$'];
            [num, den] = adrc.Simulator.normalizePlant(cfg.num, cfg.den);
            relativeDegree = numel(den) - numel(num);
            order = cfg.order;
            if order == 0
                order = relativeDegree;
            end
            [wc, wo] = adrc.Simulator.bandwidths(order, cfg.Tsettle, cfg.kob);
            lines = {sprintf('Controller bandwidth: %.3g rad/s', wc)
                     sprintf('Observer bandwidth: %.3g rad/s', wo)
                     sprintf('Plant gain: %.3g     ADRC order: %d', num(1), order)};
            if order ~= relativeDegree
                lines{end + 1} = sprintf('%s Plant relative degree is %d', char(9888), relativeDegree);
            elseif wo * cfg.dT > 1
                lines{end + 1} = sprintf('%s Observer is fast for this dT', char(9888));
            end
            app.TuningLabel.Text = lines;
        end

        function text = polynomial(~, c)
            c = c(find(c, 1):end);
            text = '';
            for i = find(c)
                power = numel(c) - i;
                term = sprintf('%.4g', abs(c(i)));
                if abs(c(i)) == 1 && power > 0
                    term = '';
                end
                if power == 1
                    term = [term 's']; %#ok<AGROW>
                elseif power > 1
                    term = sprintf('%ss^{%d}', term, power);
                end
                if c(i) < 0
                    text = [text '-' term]; %#ok<AGROW>
                elseif isempty(text)
                    text = term;
                else
                    text = [text '+' term]; %#ok<AGROW>
                end
            end
        end

        function refreshControls(app)
            app.RunButton.Text = [char(9654) '  Run'];
            if app.isRunning
                app.RunButton.Text = 'Pause';
            end
            app.HoldButton.Text = 'Hold run';
            if ~isempty(app.Held)
                app.HoldButton.Text = 'Clear held run';
            end
        end
    end

    %% Callbacks of the header and menus
    methods (Access = private)

        function toggleRun(app)
            if app.isRunning
                app.pause();
            else
                app.run();
            end
        end

        function kick(app)
            if app.Sim.isDone() || app.Sim.k == 0
                app.showStatus('Press Run first, then Kick to push the plant while it is moving.');
                return
            end
            % Push about as hard as the controller has had to so far
            strength = max(1, max(abs(app.Sim.get('u'))));
            app.Sim.kick(strength, 0.02 * app.Sim.cfg.T);
            if ~app.isRunning
                app.run();
            end
        end

        function keyPressed(app, event)
            if ~isequal(event.Modifier, {'control'})
                return
            end
            switch event.Key
                case 'space'
                    app.toggleRun();
                case 'r'
                    app.reset();
                case 'k'
                    app.kick();
                case 'h'
                    app.holdRun();
            end
        end

        function guarded(app, action)
            % Run a menu action and report a failure in a dialog
            try
                action();
            catch err
                uialert(app.UIFigure, err.message, 'ADRC app');
            end
        end

        function withFile(app, picker, filter, name, action)
            % Ask for a file name and pass it on unless the user cancels
            [file, folder] = picker(filter, 'ADRC app', name);
            figure(app.UIFigure);
            if ~isequal(file, 0)
                action(fullfile(folder, file));
            end
        end

        function exportToWorkspace(app)
            assignin('base', 'adrcRun', app.Sim.toTable());
            assignin('base', 'adrcConfig', app.Sim.cfg);
            app.showStatus('Saved the variables adrcRun and adrcConfig in the workspace.');
        end

        function popOutPlots(app)
            % Copy the plots into a normal figure for editing or publication
            if isempty(app.Plots)
                return
            end
            fig = figure('Name', 'ADRC simulation');
            app.applyTheme(fig);
            layout = tiledlayout(fig, 'flow', 'TileSpacing', 'compact');
            for i = 1:numel(app.Plots)
                p = app.Plots{i};
                ax = nexttile(layout);
                copies = copyobj(p.axes.Children, ax);
                grid(ax, 'on');
                set(ax, 'XLim', p.axes.XLim, 'YLim', p.axes.YLim);
                title(ax, strrep(p.type, '...', ''));
                xlabel(ax, p.axes.XLabel.String);
                ylabel(ax, p.axes.YLabel.String);
                named = copies(~cellfun(@isempty, get(copies, {'DisplayName'})));
                if numel(named) > 1
                    legend(ax, flipud(named), 'Location', 'best');
                end
            end
        end

        function chooseSignals(app, index)
            % Dialog for choosing what a custom plot shows
            center = app.UIFigure.Position(1:2) + app.UIFigure.Position(3:4) / 2;
            dialog = uifigure('Name', 'Signals to plot', 'WindowStyle', 'modal', ...
                'Position', [center - [150 200], 300, 400]);
            app.applyTheme(dialog);
            g = uigridlayout(dialog, [3 1], 'RowHeight', {20, '1x', 30});
            uilabel(g, 'Text', 'Ctrl+click to choose up to 8 signals');
            list = uilistbox(g, 'Multiselect', 'on', 'Items', app.SignalInfo(:, 2)', ...
                'ItemsData', app.SignalInfo(:, 1)', 'Value', app.Plots{index}.signals);
            uibutton(g, 'Text', 'Show', 'ButtonPushedFcn', @(~, ~) apply());

            function apply()
                chosen = list.Value;
                delete(dialog);
                if ~isempty(chosen)
                    app.changePlot(index, 'Custom...', chosen(1:min(end, 8)));
                end
            end
        end

        function plotTypeChanged(app, index, type)
            if strcmp(type, 'Custom...')
                % Start from what is shown now, then let the user edit it
                app.changePlot(index, type, app.Plots{index}.signals);
                app.chooseSignals(index);
            else
                app.changePlot(index, type, app.defaultSignals(type));
            end
        end

        function addPlotChosen(app, menu)
            type = menu.Value;
            menu.Value = menu.Items{1};
            if ~strcmp(type, menu.Value)
                app.addPlot(type);
                if strcmp(type, 'Custom...')
                    app.chooseSignals(numel(app.Plots));
                end
            end
        end
    end

    %% Plots
    methods (Access = private)

        function c = palette(app)
            % Colour-blind-safe series colours, stepped for each background
            if app.isDark
                c.series = {'#338ced', '#e76624', '#00a888', '#d28e05', ...
                            '#e24d8b', '#0aac23', '#9887ef', '#eb6263'};
                c.surface = '#191919';
                c.ink = '#efefef';
                c.muted = '#9c9c9c';
                c.grid = '#ffffff';
            else
                c.series = {'#257de0', '#f47230', '#00b894', '#f2a600', ...
                            '#ee7fac', '#008a17', '#6a4ce2', '#ec4647'};
                c.surface = '#ffffff';
                c.ink = '#191919';
                c.muted = '#666666';
                c.grid = '#000000';
            end
        end

        function rgba = faded(~, hex)
            rgba = [sscanf(hex(2:end), '%2x')' / 255, 0.35];
        end

        function applyTheme(app, fig)
            if ~isMATLABReleaseOlderThan('R2025a')
                names = {'light', 'dark'};
                theme(fig, names{app.isDark + 1});
            end
        end

        function signals = defaultSignals(app, type)
            signals = app.PlotTypes{strcmp(type, app.PlotTypes(:, 1)), 2};
        end

        function clearPlots(app)
            for i = 1:numel(app.Plots)
                delete(app.Plots{i}.card);
            end
            app.Plots = {};
        end

        function changePlot(app, index, type, signals)
            delete(app.Plots{index}.card);
            app.Plots{index} = struct('type', type, 'signals', {signals});
            app.buildPlots();
        end

        function buildPlots(app, rebuild)
            % Create the cards that do not exist yet and arrange all of them
            count = numel(app.Plots);
            columns = min(app.ColumnsDropDown.Value, max(count, 1));
            rows = max(1, ceil(count / columns));
            for i = 1:count
                p = app.Plots{i};
                if nargin > 1 && rebuild
                    delete(p.card);
                    p = struct('type', p.type, 'signals', {p.signals});
                end
                if ~isfield(p, 'card')
                    p = app.createPlot(p);
                end
                p.card.Layout.Row = ceil(i / columns);
                p.card.Layout.Column = mod(i - 1, columns) + 1;
                p.typeMenu.ValueChangedFcn = @(menu, ~) app.plotTypeChanged(i, menu.Value);
                p.editButton.ButtonPushedFcn = @(~, ~) app.chooseSignals(i);
                p.closeButton.ButtonPushedFcn = @(~, ~) app.removePlot(i);
                app.Plots{i} = p;
            end
            app.PlotGrid.ColumnWidth = repmat({'1x'}, 1, columns);
            % Share the height between a few rows, but scroll rather than squash many
            app.PlotGrid.RowHeight = repmat({'1x'}, 1, rows);
            if rows > 2
                app.PlotGrid.RowHeight = repmat({230}, 1, rows);
            end
            app.redraw(true);
        end

        function p = createPlot(app, p)
            c = app.palette();
            p.card = uipanel(app.PlotGrid);
            legendRows = ceil(numel(p.signals) / 4);
            g = uigridlayout(p.card, [3 4], 'RowHeight', {24, 17 * legendRows, '1x'}, ...
                'ColumnWidth', {190, 60, '1x', 26}, 'Padding', [8 4 8 6], 'RowSpacing', 2);
            p.typeMenu = uidropdown(g, 'Items', app.PlotTypes(:, 1)', 'Value', p.type, ...
                'FontWeight', 'bold', 'Tooltip', 'Choose what this plot shows');
            p.editButton = uibutton(g, 'Text', 'Edit', 'Tooltip', 'Choose signals', ...
                'Visible', strcmp(p.type, 'Custom...'));
            p.closeButton = uibutton(g, 'Text', char(10005), 'Tooltip', 'Remove this plot');
            app.place(p.closeButton, 1, 4);

            ax = uiaxes(g);
            app.place(ax, 3, [1 4]);
            hold(ax, 'on');
            set(ax, 'Color', c.surface, 'XColor', c.muted, 'YColor', c.muted, ...
                'GridColor', c.grid, 'GridAlpha', 0.1, 'XGrid', 'on', 'YGrid', 'on', ...
                'Box', 'off', 'FontSize', 11, 'TickLength', [0 0]);
            p.axes = ax;
            p.marker = gobjects(0);
            key = uilabel(g, 'Text', '', 'Interpreter', 'html', 'FontSize', 11, 'WordWrap', 'on');
            app.place(key, 2, [1 4]);

            if strcmp(p.type, 'Phase portrait')
                p.ghosts = plot(ax, nan, nan, 'Color', app.faded(c.series{1}), 'LineWidth', 1.2);
                p.lines = plot(ax, nan, nan, 'Color', c.series{1}, 'LineWidth', 1.8);
                p.marker = plot(ax, nan, nan, 'o', 'MarkerSize', 9, ...
                    'MarkerFaceColor', c.series{1}, 'MarkerEdgeColor', c.surface);
                key.Text = 'Output rate against output; the dot is the present';
                xlabel(ax, 'Output y');
                ylabel(ax, 'Output rate');
                return
            end

            p.ghosts = gobjects(1, numel(p.signals));
            p.lines = gobjects(1, numel(p.signals));
            used = [];
            entries = cell(1, numel(p.signals));
            for i = 1:numel(p.signals)
                [~, label, slot, style] = ...
                    app.SignalInfo{strcmp(p.signals{i}, app.SignalInfo(:, 1)), :};
                color = c.muted;
                if slot > 0
                    % Keep each signal's own colour unless this plot already uses it
                    if any(used == slot)
                        slot = find(~ismember(1:8, used), 1);
                    end
                    used(end + 1) = slot; %#ok<AGROW>
                    color = c.series{slot};
                end
                p.ghosts(i) = plot(ax, nan, nan, style, 'LineWidth', 1.2, ...
                    'Color', app.faded(color));
                p.lines(i) = plot(ax, nan, nan, style, 'LineWidth', 1.8, ...
                    'Color', color, 'DisplayName', label);
                entries{i} = app.legendEntry(color, style, label);
            end
            key.Text = strjoin(entries, ' &nbsp; ');
            xlabel(ax, 'Time (s)');
        end

        function html = legendEntry(~, color, style, label)
            % A line sample and its name. Legends inside the axes look the same
            % but make every frame several times slower to draw.
            sample = repmat(char(9473), 1, 2);          % Solid
            if strcmp(style, '--')
                sample = repmat(char(9477), 1, 2);      % Dashed
            elseif strcmp(style, 'o')
                sample = char(9679);
            end
            html = sprintf('<b style="color:%s;">%s</b> %s', color, sample, label);
        end
    end

    %% Construction of the window
    methods (Access = private)

        function createFigure(app)
            screen = get(groot, 'ScreenSize');
            sz = min([1360 860], max([900 600], screen(3:4) - [80 140]));
            app.UIFigure = uifigure('Visible', 'off', 'Name', 'ADRC Simulation', ...
                'Position', [max(1, (screen(3:4) - sz) / 2), sz], ...
                'WindowKeyPressFcn', @(~, event) app.keyPressed(event));
            app.applyTheme(app.UIFigure);
            app.createMenus();
            root = uigridlayout(app.UIFigure, [3 2], 'RowHeight', {34, '1x', 20}, ...
                'ColumnWidth', {310, '1x'}, 'Padding', [12 8 12 10], ...
                'RowSpacing', 8, 'ColumnSpacing', 12);
            app.createHeader(root);
            app.createSettings(root);
            app.createWorkArea(root);
            app.StatusLabel = uilabel(root, 'Text', '');
            app.place(app.StatusLabel, 3, [1 2]);
            app.refreshRows();
        end

        function createMenus(app)
            item = @(parent, text, action, varargin) uimenu(parent, 'Text', text, ...
                'MenuSelectedFcn', @(~, ~) app.guarded(action), varargin{:});

            m = uimenu(app.UIFigure, 'Text', 'File');
            item(m, 'Open configuration...', @() app.withFile(@uigetfile, '*.json', '', ...
                @(file) app.loadConfig(file)));
            item(m, 'Save configuration...', @() app.withFile(@uiputfile, '*.json', ...
                'adrc_config.json', @(file) app.saveConfig(file)));
            item(m, 'Export run to CSV...', @() app.withFile(@uiputfile, '*.csv', ...
                'adrc_run.csv', @(file) writetable(app.Sim.toTable(), file)), 'Separator', 'on');
            item(m, 'Export run to workspace', @() app.exportToWorkspace());
            item(m, 'Save window as image...', @() app.withFile(@uiputfile, {'*.png'; '*.pdf'}, ...
                'adrc_app.png', @(file) app.saveImage(file)), 'Separator', 'on');
            item(m, 'Open plots in a figure', @() app.popOutPlots());

            m = uimenu(app.UIFigure, 'Text', 'View');
            if ~isMATLABReleaseOlderThan('R2025a')
                item(m, 'Switch light/dark', @() app.setDark(~app.isDark));
            end
            item(m, 'Default plots', @() app.setPlots(app.DefaultPlots));

            m = uimenu(app.UIFigure, 'Text', 'Help');
            item(m, 'Keyboard shortcuts', @() uialert(app.UIFigure, sprintf( ...
                ['Ctrl+Space  Run or pause\nCtrl+R  Reset\nCtrl+K  Kick the plant\n' ...
                 'Ctrl+H  Hold this run for comparison']), 'Keyboard shortcuts', 'Icon', 'info'));
            item(m, 'Documentation', @() web( ...
                'https://github.com/MRGilak/Active-Disturbance-Rejection-Controller', '-browser'));
        end

        function createHeader(app, root)
            g = uigridlayout(root, [1 8], 'Padding', [0 0 0 0], 'ColumnSpacing', 8, ...
                'ColumnWidth', {110, 110, 70, 70, 110, 50, 110, '1x'});
            app.place(g, 1, [1 2]);
            app.RunButton = uibutton(g, 'Text', '', 'FontWeight', 'bold', 'FontSize', 14, ...
                'BackgroundColor', '#1b64be', 'FontColor', 'w', ...
                'Tooltip', 'Run or pause (Ctrl+Space)', 'ButtonPushedFcn', @(~, ~) app.toggleRun());
            app.ResetButton = uibutton(g, 'Text', 'Reset', ...
                'Tooltip', 'Back to time zero with the current settings (Ctrl+R)', ...
                'ButtonPushedFcn', @(~, ~) app.reset());
            uibutton(g, 'Text', 'Finish', 'Tooltip', 'Compute the rest of the run immediately', ...
                'ButtonPushedFcn', @(~, ~) app.finish());
            uibutton(g, 'Text', 'Kick', ...
                'Tooltip', 'Push the plant with a short disturbance (Ctrl+K)', ...
                'ButtonPushedFcn', @(~, ~) app.kick());
            app.HoldButton = uibutton(g, 'Text', '', 'Tooltip', ...
                'Keep this run in the background to compare with the next one (Ctrl+H)', ...
                'ButtonPushedFcn', @(~, ~) app.holdRun());
            uilabel(g, 'Text', 'Speed', 'HorizontalAlignment', 'right');
            app.SpeedDropDown = uidropdown(g, 'Items', ...
                {'0.1x', '0.25x', '0.5x', 'Real time', '2x', '5x', '10x', 'Maximum'}, ...
                'ItemsData', [0.1 0.25 0.5 1 2 5 10 inf], 'Value', 1);
            ax = app.plainAxes(g);
            set(ax, 'XLim', [0 1], 'YLim', [-1 1]);
            plot(ax, [0 1], [0 0], 'LineWidth', 4, 'Color', [0.5 0.5 0.5 0.25]);
            app.Progress = plot(ax, [0 0], [0 0], 'LineWidth', 4, 'Color', '#257de0');
        end

        function createWorkArea(app, root)
            g = uigridlayout(root, [4 1], 'RowHeight', {66, 78, 24, '1x'}, ...
                'Padding', [0 0 0 0], 'RowSpacing', 8);
            app.place(g, 2, 2);

            count = size(app.TileInfo, 1);
            tiles = uigridlayout(g, [1 count], 'Padding', [0 0 0 0], 'ColumnSpacing', 8);
            for i = 1:count
                [name, label] = app.TileInfo{i, 1:2};
                t = uigridlayout(uipanel(tiles), [3 1], 'RowHeight', {15, 22, 13}, ...
                    'Padding', [8 3 4 3], 'RowSpacing', 2);
                uilabel(t, 'Text', label, 'FontSize', 11);
                app.Tiles.(name) = uilabel(t, 'Text', '', 'FontSize', 17, 'FontWeight', 'bold');
                app.Tiles.([name 'Held']) = uilabel(t, 'Text', '', 'FontSize', 10);
            end

            app.createLiveView(uigridlayout(uipanel(g), [1 2], 'Padding', [6 2 6 2], ...
                'ColumnWidth', {'1x', 110}));

            bar = uigridlayout(g, [1 6], 'Padding', [0 0 0 0], 'ColumnSpacing', 8, ...
                'ColumnWidth', {190, '1x', 80, 110, 60, 60});
            uidropdown(bar, 'Items', [{'+ Add plot'}, app.PlotTypes(:, 1)'], ...
                'Tooltip', 'Add another plot', ...
                'ValueChangedFcn', @(menu, ~) app.addPlotChosen(menu));
            label = uilabel(bar, 'Text', 'Time window', 'HorizontalAlignment', 'right');
            app.place(label, 1, 3);
            app.WindowDropDown = uidropdown(bar, 'Items', ...
                {'Whole run', 'Last 1 s', 'Last 2 s', 'Last 5 s', 'Last 10 s', 'Last 30 s'}, ...
                'ItemsData', [inf 1 2 5 10 30], 'Value', inf, ...
                'ValueChangedFcn', @(~, ~) app.redraw(true));
            uilabel(bar, 'Text', 'Columns', 'HorizontalAlignment', 'right');
            app.ColumnsDropDown = uidropdown(bar, 'Items', {'1', '2', '3'}, ...
                'ItemsData', [1 2 3], 'Value', 2, 'ValueChangedFcn', @(~, ~) app.buildPlots());

            app.PlotGrid = uigridlayout(g, [1 1], 'Padding', [0 0 0 0], 'RowSpacing', 8, ...
                'ColumnSpacing', 8, 'Scrollable', 'on');
        end

        function createLiveView(app, parent)
            % The output drawn as a block on a track, chasing the reference
            ax = app.plainAxes(parent);
            ax.YLim = [-0.8 1.4];
            v.axes = ax;
            v.track = plot(ax, [-1e9 1e9], [-0.55 -0.55], 'LineWidth', 1.5);
            v.ref = plot(ax, [0 0], [-0.55 0.75], '--', 'LineWidth', 1.5);
            v.refText = text(ax, 0, 1.05, 'Reference', 'HorizontalAlignment', 'center', ...
                'FontSize', 11, 'Clipping', 'on');
            v.block = patch(ax, 'XData', [-1 1 1 -1], 'YData', [-0.5 -0.5 0.4 0.4], ...
                'EdgeColor', 'none');
            v.force = plot(ax, [0 0], [-0.05 -0.05], 'LineWidth', 4);
            v.est = plot(ax, 0, -0.05, 'o', 'MarkerSize', 9, 'LineWidth', 1.5);
            v.key = uilabel(parent, 'Text', '', 'Interpreter', 'html', 'FontSize', 11);
            v.range = [-1 1];
            v.uMax = 0;
            app.Live = v;
            app.styleLiveView();
        end

        function styleLiveView(app)
            c = app.palette();
            v = app.Live;
            set([v.track, v.ref], 'Color', c.muted);
            v.refText.Color = c.ink;
            v.block.FaceColor = c.series{1};
            set(v.est, 'MarkerFaceColor', c.series{2}, 'Color', c.surface);
            v.force.Color = c.series{3};
            v.key.Text = strjoin({app.legendEntry(c.series{1}, '-', 'Output'), ...
                app.legendEntry(c.series{2}, 'o', 'Estimate'), ...
                app.legendEntry(c.series{3}, '-', 'Control effort')}, '<br>');
        end

        function ax = plainAxes(~, parent)
            % Axes used as a drawing surface: no ticks, toolbar or zooming
            ax = uiaxes(parent);
            hold(ax, 'on');
            ax.XAxis.Visible = 'off';
            ax.YAxis.Visible = 'off';
            ax.Color = 'none';
            ax.Toolbar.Visible = 'off';
            disableDefaultInteractivity(ax);
        end

        function createSettings(app, root)
            tabs = uitabgroup(root);
            app.place(tabs, 2, 1);
            live = [' ' char(8226)];       % Marks settings that apply immediately

            g = app.settingsTab(tabs, 'Control');
            app.addHeading(g, 'Tuning');
            app.addSlider(g, 'Tsettle', ['Settling time (s)' live], 1, [0.1 10], ...
                'Desired closed-loop settling time');
            app.addSlider(g, 'kob', ['Observer ratio' live], 10, [1 50], ...
                'Observer bandwidth divided by controller bandwidth (kob)');
            app.addNumber(g, 'b0', ['Control gain b0' live], 1.6, [-inf inf], ...
                'Estimate of the plant high-frequency gain');
            app.place(uibutton(g, 'Text', 'Set b0 to the plant gain', ...
                'ButtonPushedFcn', @(~, ~) app.matchGainPressed()), app.newRow(g, 24), [1 2]);
            app.TuningLabel = app.addText(g, 64);
            app.addHeading(g, 'Actuator limits');
            app.addCheck(g, 'uMaxOn', ['Limit maximum' live], false, '');
            app.addNumber(g, 'uMax', ['Maximum u' live], 10, [-inf inf], '');
            app.addCheck(g, 'uMinOn', ['Limit minimum' live], false, '');
            app.addNumber(g, 'uMin', ['Minimum u' live], -10, [-inf inf], '');
            app.addHeading(g, 'Structure');
            app.addDrop(g, 'order', 'ADRC order', {'Automatic', '1', '2', '3', '4'}, 0:4, ...
                'Automatic uses the relative degree of the plant');
            app.addDrop(g, 'numObservers', 'Cascaded observers', {'1', '2', '3', '4'}, 1:4, ...
                'More than one uses the cascaded ESO');
            app.addHeading(g, 'Tracking differentiator');
            app.addDrop(g, 'tdMethod', 'Method', {'None', 'Euler filter', 'Time optimal', ...
                'Linear', 'Robust exact', 'Improved nonlinear'}, app.TDInfo(:, 1)', ...
                'Smooths the reference and supplies its derivative');
            for i = 1:4
                app.addNumber(g, sprintf('td%d', i), '', 1, [-inf inf], '');
            end

            g = app.settingsTab(tabs, 'Plant');
            app.addHeading(g, 'Transfer function');
            names = [{'Choose...'}, app.Presets(:, 1)'];
            app.addDrop(g, 'preset', 'Example', names, names, 'Load an example plant');
            app.addTextField(g, 'num', 'Numerator', '1.6', ...
                'Coefficients from the highest power down, e.g. 2 1 for 2s+1');
            app.addTextField(g, 'den', 'Denominator', '1 7.3 2.1', ...
                'Coefficients from the highest power down');
            app.PlantLabel = app.addText(g, 70);
            set(app.PlantLabel, 'Interpreter', 'latex', 'FontSize', 16, ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'center');
            app.addHeading(g, 'Input delay');
            app.addNumber(g, 'plantDelay', 'Plant delay (s)', 0, [0 inf], '');
            app.addCheck(g, 'delayKnown', 'Controller knows it', true, ...
                'Clear to give the controller a different delay');
            app.addNumber(g, 'ctrlDelay', 'Assumed delay (s)', 0, [0 inf], '');
            app.addHeading(g, 'Simulation');
            app.addNumber(g, 'T', 'Duration (s)', 10, [0 inf], '');
            app.addNumber(g, 'dt', 'Simulation step dt (s)', 0.001, [0 inf], '');
            app.addNumber(g, 'dTctrl', 'Control period dT (s)', 0.01, [0 inf], '');

            g = app.settingsTab(tabs, 'Signals');
            types = {'Step', 'Sine', 'Square', 'Sawtooth', 'Ramp'};
            app.addHeading(g, 'Reference');
            app.addDrop(g, 'refType', ['Shape' live], types, types, '');
            app.addNumber(g, 'refAmp', ['Amplitude' live], 1, [-inf inf], ...
                'For a ramp this is the slope');
            app.addNumber(g, 'refStart', ['Start (s)' live], 0, [0 inf], '');
            app.addNumber(g, 'refFreq', ['Frequency (Hz)' live], 0.2, [0 inf], '');
            app.addNumber(g, 'refPhase', ['Phase (deg)' live], 0, [-inf inf], '');
            app.addHeading(g, 'Input disturbance');
            types = [{'None'}, types];
            app.addDrop(g, 'distType', ['Shape' live], types, types, ...
                'Added to the plant input; unknown to the controller');
            app.addNumber(g, 'distAmp', ['Amplitude' live], 2, [-inf inf], ...
                'For a ramp this is the slope');
            app.addNumber(g, 'distStart', ['Start (s)' live], 5, [0 inf], '');
            app.addNumber(g, 'distFreq', ['Frequency (Hz)' live], 0.5, [0 inf], '');
            app.addHeading(g, 'Measurement noise');
            app.addNumber(g, 'noiseStd', ['Std deviation' live], 0, [0 inf], '');

            % Remove the surplus rows that the grids added while being filled
            for g = reshape(findall(tabs, 'Type', 'uigridlayout'), 1, [])
                g.RowHeight = g.RowHeight(1:g.UserData);
            end
        end

        function matchGainPressed(app)
            app.matchGain();
            app.settingChanged('b0');
        end

        function g = settingsTab(~, tabs, name)
            g = uigridlayout(uitab(tabs, 'Title', name), [1 2], 'UserData', 0, ...
                'ColumnWidth', {150, '1x'}, 'RowSpacing', 5, 'Scrollable', 'on', ...
                'Padding', [10 8 10 4]);
        end

        function row = newRow(~, g, height)
            % UserData counts the rows in use: the grid adds rows of its own
            % whenever a component is created, so its RowHeight cannot be used
            row = g.UserData + 1;
            g.UserData = row;
            g.RowHeight{row} = height;
        end

        function place(~, component, row, column)
            component.Layout.Row = row;
            component.Layout.Column = column;
        end

        function addHeading(app, g, text)
            app.place(uilabel(g, 'Text', text, 'FontWeight', 'bold', 'FontSize', 13, ...
                'VerticalAlignment', 'bottom'), app.newRow(g, 24), [1 2]);
        end

        function label = addText(app, g, height)
            label = uilabel(g, 'Text', '', 'VerticalAlignment', 'top');
            app.place(label, app.newRow(g, height), [1 2]);
        end

        function addControl(app, g, name, label, control, tooltip)
            % Put a label and its control in a new row and watch for changes
            row = app.newRow(g, 24);
            h = uilabel(g, 'Text', label, 'Tooltip', tooltip);
            app.place(h, row, 1);
            app.place(control, row, 2);
            control.Tooltip = tooltip;
            control.ValueChangedFcn = @(~, ~) app.settingChanged(name);
            app.C.(name) = control;
            app.Rows.(name) = struct('grid', g, 'index', row, 'label', h);
        end

        function addNumber(app, g, name, label, value, limits, tooltip)
            app.addControl(g, name, label, uieditfield(g, 'numeric', 'Limits', limits, ...
                'Value', value, 'ValueDisplayFormat', '%.6g'), tooltip);
        end

        function addTextField(app, g, name, label, value, tooltip)
            app.addControl(g, name, label, uieditfield(g, 'text', 'Value', value), tooltip);
        end

        function addDrop(app, g, name, label, items, data, tooltip)
            app.addControl(g, name, label, ...
                uidropdown(g, 'Items', items, 'ItemsData', data), tooltip);
        end

        function addCheck(app, g, name, label, value, tooltip)
            app.addControl(g, name, label, uicheckbox(g, 'Text', '', 'Value', value), tooltip);
        end

        function addSlider(app, g, name, label, value, limits, tooltip)
            % A number with a slider below it that retunes while being dragged
            app.addNumber(g, name, label, value, [1e-3 1e4], tooltip);
            slider = uislider(g, 'Limits', limits, 'Value', value, 'MajorTicks', [], ...
                'MinorTicks', [], 'Tooltip', tooltip, ...
                'ValueChangingFcn', @(~, event) app.sliderMoved(name, event.Value), ...
                'ValueChangedFcn', @(~, event) app.sliderMoved(name, event.Value));
            app.place(slider, app.newRow(g, 14), [1 2]);
            app.Rows.(name).slider = slider;
        end

        function sliderMoved(app, name, value)
            app.C.(name).Value = round(value, 3, 'significant');
            app.settingChanged(name);
        end
    end
end
