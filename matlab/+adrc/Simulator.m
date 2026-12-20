classdef Simulator < handle
    %SIMULATOR Step-by-step closed-loop simulation of an ADRC-controlled plant.
    %   The plant is a strictly proper transfer function driven through an
    %   optional input delay, with an input disturbance and measurement noise.
    %   The simulation advances a chosen number of steps at a time, so it can be
    %   animated, paused, and retuned while it runs:
    %
    %       cfg = adrc.Simulator.defaultConfig();
    %       cfg.num = 1.6;  cfg.den = [1 7.3 2.1];  cfg.b0 = 1.6;
    %       sim = adrc.Simulator(cfg);
    %       sim.advance(5000);          % first 5 s at dt = 1 ms
    %       cfg.Tsettle = 0.5;
    %       sim.update(cfg);            % retune without restarting
    %       sim.advance(inf);           % run to the end
    %       plot(sim.time, sim.get('y'));

    properties (SetAccess = private)
        cfg                     % Configuration in use
        k = 0                   % Number of samples simulated so far
        N                       % Total number of samples
        order                   % ADRC order
        relativeDegree          % Relative degree of the plant
        plantGain               % High-frequency gain of the plant (the ideal b0)
        diverged = false        % True if the output grew without bound
    end

    properties (Constant)
        % Logged signals, in the order they are stored
        signals = {'r', 'rf', 'rd', 'y', 'ym', 'yhat', 'dy', 'dyhat', ...
                   'e', 'eo', 'u', 'ua', 'd', 'f', 'fhat'}
        % Fields of cfg that update() can change during a run
        liveFields = {'Tsettle', 'kob', 'b0', 'uMin', 'uMax', ...
                      'refType', 'refAmp', 'refFreq', 'refStart', 'refPhase', ...
                      'distType', 'distAmp', 'distFreq', 'distStart', 'noiseStd'}
    end

    properties (Access = private)
        A; B; C                 % Continuous plant
        Ad; Bd                  % Discrete plant
        CAr; CAB                % y^(order) = CAr*x + CAB*(ua + d)
        x                       % Plant state
        controller
        td                      % Copy of the controller's TD, for logging
        samplesPerControl
        uBuffer                 % Plant input delay line (circular)
        u = 0
        rf = 0
        rd = 0
        xhat
        log
        rng
        kickAmp = 0
        kickEnd = -inf
    end

    methods
        function obj = Simulator(cfg)
            defaults = adrc.Simulator.defaultConfig();
            if nargin < 1
                cfg = defaults;
            end
            for name = fieldnames(defaults)'
                if ~isfield(cfg, name{1})
                    cfg.(name{1}) = defaults.(name{1});
                end
            end
            adrc.Simulator.validate(cfg);
            obj.cfg = cfg;

            % Plant in controllable canonical form
            [num, den] = adrc.Simulator.normalizePlant(cfg.num, cfg.den);
            nx = numel(den) - 1;
            obj.A = [-den(2:end); eye(nx - 1, nx)];
            obj.B = [1; zeros(nx - 1, 1)];
            obj.C = [zeros(1, nx - numel(num)), num];
            obj.relativeDegree = nx - numel(num) + 1;
            obj.plantGain = num(1);

            % Exact zero-order-hold discretization; also valid when A is singular
            M = expm([obj.A, obj.B; zeros(1, nx + 1)] * cfg.dt);
            obj.Ad = M(1:nx, 1:nx);
            obj.Bd = M(1:nx, end);

            obj.order = cfg.order;
            if obj.order == 0
                obj.order = obj.relativeDegree;
            end
            % The total disturbance seen by the ESO is only defined when the
            % controller order matches the relative degree.
            if obj.order == obj.relativeDegree
                obj.CAr = obj.C * obj.A^obj.order;
                obj.CAB = obj.C * obj.A^(obj.order - 1) * obj.B;
            else
                obj.CAr = nan(1, nx);
                obj.CAB = nan;
            end

            % Controller
            obj.samplesPerControl = max(1, round(cfg.dT / cfg.dt));
            dTctrl = obj.samplesPerControl * cfg.dt;
            args = {'Tsettle', cfg.Tsettle, 'kob', cfg.kob, 'b0', cfg.b0, ...
                    'uMin', cfg.uMin, 'uMax', cfg.uMax, 'dT', dTctrl, ...
                    'inputDelay', cfg.ctrlDelay, 'numObservers', cfg.numObservers};
            if ~strcmp(cfg.tdMethod, 'none')
                args = [args, {'TD_method', cfg.tdMethod, 'TD_params', cfg.tdParams}];
                obj.td = adrc.TD(cfg.tdMethod, dTctrl, cfg.tdParams{:});
            end
            obj.controller = adrc.ADRC(obj.order);
            obj.controller.initialize(args{:});

            obj.N = round(cfg.T / cfg.dt) + 1;
            obj.x = zeros(nx, 1);
            obj.xhat = zeros(obj.order + 1, 1);
            obj.uBuffer = zeros(round(cfg.plantDelay / cfg.dt), 1);
            obj.log = nan(obj.N, numel(obj.signals));
            obj.rng = RandStream('mt19937ar', 'Seed', cfg.seed);
        end

        function advance(obj, steps)
            %ADVANCE Simulate up to the given number of steps of length dt.
            last = min(obj.N, obj.k + steps);
            c = obj.cfg;
            nDelay = numel(obj.uBuffer);
            for i = obj.k + 1:last
                t = (i - 1) * c.dt;
                r = adrc.Simulator.waveform(c.refType, c.refAmp, c.refFreq, c.refStart, c.refPhase, t);
                d = adrc.Simulator.waveform(c.distType, c.distAmp, c.distFreq, c.distStart, 0, t);
                if t < obj.kickEnd
                    d = d + obj.kickAmp;
                end

                y = obj.C * obj.x;
                ym = y;
                if c.noiseStd > 0
                    ym = y + c.noiseStd * randn(obj.rng);
                end

                % Controller runs at its own rate; its output is held in between
                if mod(i - 1, obj.samplesPerControl) == 0
                    obj.u = obj.controller.step(r, ym);
                    obj.xhat = obj.controller.getEstimatedStates();
                    if isempty(obj.td)
                        obj.rf = r;
                    else
                        obj.td.update(r);
                        obj.rf = obj.td.y;
                        obj.rd = obj.td.yd;
                    end
                end

                if nDelay > 0
                    slot = mod(i - 1, nDelay) + 1;
                    ua = obj.uBuffer(slot);
                    obj.uBuffer(slot) = obj.u;
                else
                    ua = obj.u;
                end

                dx = obj.A * obj.x + obj.B * (ua + d);
                f = obj.CAr * obj.x + obj.CAB * (ua + d) - c.b0 * ua;
                dyhat = nan;
                if obj.order >= 2
                    dyhat = obj.xhat(2);
                end
                obj.log(i, :) = [r, obj.rf, obj.rd, y, ym, obj.xhat(1), obj.C * dx, dyhat, ...
                                 r - y, y - obj.xhat(1), obj.u, ua, d, f, obj.xhat(end)];
                obj.k = i;

                obj.x = obj.Ad * obj.x + obj.Bd * (ua + d);
                if ~(abs(y) < 1e9)
                    obj.diverged = true;
                    obj.N = i;
                    return
                end
            end
        end

        function pending = update(obj, cfg)
            %UPDATE Apply changed settings without restarting.
            %   Returns the names of changed settings that need a new run.
            adrc.Simulator.validate(cfg);
            old = obj.cfg;
            pending = {};
            for name = fieldnames(old)'
                if isfield(cfg, name{1}) && ~isequal(cfg.(name{1}), old.(name{1}))
                    if any(strcmp(name{1}, obj.liveFields))
                        obj.cfg.(name{1}) = cfg.(name{1});
                    else
                        pending{end + 1} = name{1}; %#ok<AGROW>
                    end
                end
            end
            c = obj.cfg;
            if c.Tsettle ~= old.Tsettle || c.kob ~= old.kob
                [wc, wo] = adrc.Simulator.bandwidths(obj.order, c.Tsettle, c.kob);
                obj.controller.updateTuning(wc, wo);
            end
            if c.b0 ~= old.b0
                obj.controller.setControlGain(c.b0);
            end
            obj.controller.setSaturation(c.uMin, c.uMax);
        end

        function kick(obj, amplitude, duration)
            %KICK Add a rectangular input disturbance pulse starting now.
            obj.kickAmp = amplitude;
            obj.kickEnd = obj.k * obj.cfg.dt + duration;
        end

        function tf = isDone(obj)
            tf = obj.k >= obj.N;
        end

        function t = time(obj, idx)
            %TIME Time of every simulated sample, or of the given samples.
            if nargin < 2
                idx = 1:obj.k;
            end
            t = (idx(:) - 1) * obj.cfg.dt;
        end

        function v = get(obj, signal, idx)
            %GET Logged values of one signal, optionally at the given samples.
            if nargin < 3
                idx = 1:obj.k;
            end
            v = obj.log(idx, strcmp(signal, obj.signals));
        end

        function tbl = toTable(obj)
            %TOTABLE All logged signals with time as the first column.
            tbl = array2table([obj.time(), obj.log(1:obj.k, :)], ...
                'VariableNames', [{'t'}, obj.signals]);
        end

        function m = metrics(obj)
            %METRICS Performance figures for the run so far.
            %   Step figures are measured from the most recent change of the
            %   reference and are NaN for other references or if not reached yet.
            m = struct('riseTime', nan, 'overshoot', nan, 'settlingTime', nan, ...
                       'IAE', nan, 'ISE', nan, 'ITAE', nan, 'uPeak', nan, 'uTV', nan);
            if obj.k < 2
                return
            end
            dt = obj.cfg.dt;
            e = obj.get('e');
            effort = obj.get('u');
            m.IAE = sum(abs(e)) * dt;
            m.ISE = sum(e.^2) * dt;
            m.ITAE = sum(obj.time() .* abs(e)) * dt;
            m.uPeak = max(abs(effort));
            m.uTV = sum(abs(diff(effort)));

            if ~strcmp(obj.cfg.refType, 'Step')
                return
            end
            r = obj.get('r');
            y = obj.get('y');
            i0 = find(diff(r) ~= 0, 1, 'last') + 1;
            if isempty(i0)
                i0 = 1;
            end
            span = r(end) - y(i0);
            if abs(span) < 1e-9
                return
            end
            z = (y(i0:end) - y(i0)) / span;     % 0 at the change, 1 at the target
            i10 = find(z >= 0.1, 1);
            i90 = find(z >= 0.9, 1);
            if ~isempty(i90)
                m.riseTime = (i90 - i10) * dt;
                m.overshoot = max(0, max(z) - 1) * 100;
            end
            outside = find(abs(z - 1) > 0.02, 1, 'last');
            if isempty(outside)
                m.settlingTime = 0;
            elseif outside < numel(z)
                m.settlingTime = outside * dt;
            end
        end
    end

    methods (Static)
        function cfg = defaultConfig()
            cfg = struct( ...
                'num', 1.6, 'den', [1 7.3 2.1], ...     % Plant
                'plantDelay', 0, ...                    % Plant input delay (s)
                'order', 0, ...                         % ADRC order, 0 = relative degree
                'Tsettle', 1, 'kob', 10, 'b0', 1.6, ... % Tuning
                'uMin', -inf, 'uMax', inf, ...
                'ctrlDelay', 0, ...                     % Delay known to the controller (s)
                'numObservers', 1, ...
                'tdMethod', 'none', 'tdParams', {{}}, ...
                'refType', 'Step', 'refAmp', 1, 'refFreq', 0.2, ...
                'refStart', 0, 'refPhase', 0, ...
                'distType', 'None', 'distAmp', 0, 'distFreq', 0.5, 'distStart', 0, ...
                'noiseStd', 0, 'seed', 0, ...
                'dt', 0.001, 'dT', 0.01, 'T', 10);
        end

        function validate(cfg)
            %VALIDATE Raise a readable error if the configuration cannot be run.
            check = @(ok, msg) assert(ok, 'ADRC:Simulator:Config', '%s', msg);
            adrc.Simulator.normalizePlant(cfg.num, cfg.den);
            check(cfg.dt > 0 && cfg.dT > 0 && cfg.T > 0, 'dt, dT and T must be positive.');
            check(cfg.dT >= cfg.dt, 'The controller period dT must be at least dt.');
            check(cfg.T / cfg.dt <= 2e6, 'Too many samples: increase dt or reduce T.');
            check(cfg.Tsettle > 0 && cfg.kob > 0, 'Tsettle and kob must be positive.');
            check(isfinite(cfg.b0) && cfg.b0 ~= 0, 'b0 must not be zero.');
            check(cfg.uMin < cfg.uMax, 'uMin must be less than uMax.');
            check(cfg.plantDelay >= 0 && cfg.ctrlDelay >= 0, 'Delays cannot be negative.');
            check(cfg.noiseStd >= 0, 'The noise level cannot be negative.');
        end

        function [num, den] = normalizePlant(num, den)
            %NORMALIZEPLANT Strip leading zeros and make the denominator monic.
            check = @(ok, msg) assert(ok, 'ADRC:Simulator:Plant', '%s', msg);
            check(~isempty(num) && ~isempty(den) && all(isfinite([num(:); den(:)])), ...
                'Enter the coefficients as numbers separated by spaces.');
            num = reshape(num(find(num, 1):end), 1, []);
            den = reshape(den(find(den, 1):end), 1, []);
            check(~isempty(num), 'The numerator cannot be zero.');
            check(numel(den) >= 2 && numel(den) <= 5, 'The plant order must be between 1 and 4.');
            check(numel(num) < numel(den), ...
                'The plant must be strictly proper (numerator degree below denominator degree).');
            num = num / den(1);
            den = den / den(1);
        end

        function [wc, wo] = bandwidths(order, Tsettle, kob)
            %BANDWIDTHS Controller and observer bandwidths, as in ADRC.initialize.
            wc = 2 * (order + 1) / Tsettle;
            wo = kob * wc;
        end

        function v = waveform(type, amp, freq, start, phase, t)
            %WAVEFORM Value at time t of a signal that is zero before start.
            v = 0;
            if t < start
                return
            end
            t = t - start;
            cycles = freq * t + phase / (2 * pi);
            switch type
                case 'Step'
                    v = amp;
                case 'Sine'
                    v = amp * sin(2 * pi * cycles);
                case 'Square'
                    v = amp * (1 - 2 * (mod(cycles, 1) >= 0.5));
                case 'Sawtooth'
                    v = amp * (2 * mod(cycles, 1) - 1);
                case 'Ramp'
                    v = amp * t;
            end
        end
    end
end
