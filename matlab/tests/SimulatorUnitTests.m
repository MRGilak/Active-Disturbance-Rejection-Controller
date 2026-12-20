classdef SimulatorUnitTests < matlab.unittest.TestCase

    methods (Static)
        function sim = simulate(varargin)
            cfg = adrc.Simulator.defaultConfig();
            for i = 1:2:numel(varargin)
                cfg.(varargin{i}) = varargin{i + 1};
            end
            sim = adrc.Simulator(cfg);
            sim.advance(inf);
        end
    end

    methods (Test)

        function testTracksStepForEveryOrder(tc)
            for n = 1:4
                sim = tc.simulate('num', 1, 'den', poly(-ones(1, n)), 'b0', 1, 'dT', 0.001);
                y = sim.get('y');
                tc.verifyEqual(sim.order, n);
                tc.verifyEqual(y(end), 1, 'AbsTol', 1e-2);
            end
        end

        function testIntegratorPlant(tc)
            % The state matrix is singular, so it cannot be inverted to discretize
            sim = tc.simulate('num', 1, 'den', [1 0 0], 'b0', 1);
            y = sim.get('y');
            tc.verifyEqual(y(end), 1, 'AbsTol', 1e-3);
        end

        function testMatchesHandWrittenLoop(tc)
            cfg = adrc.Simulator.defaultConfig();
            cfg.plantDelay = 0.05;
            cfg.ctrlDelay = 0.05;
            cfg.uMax = 5;
            sim = adrc.Simulator(cfg);
            sim.advance(inf);

            c = adrc.ADRC(2);
            c.initialize('Tsettle', 1, 'kob', 10, 'b0', 1.6, 'uMax', 5, ...
                         'dT', 0.01, 'inputDelay', 0.05);
            A = [-7.3 -2.1; 1 0]; B = [1; 0]; C = [0 1.6];
            Ad = expm(A * 0.001); Bd = A \ ((Ad - eye(2)) * B);
            x = [0; 0]; u = 0; buffer = zeros(50, 1); y = zeros(sim.N, 1);
            for k = 1:sim.N
                y(k) = C * x;
                if mod(k - 1, 10) == 0
                    u = c.step(1, y(k));
                end
                x = Ad * x + Bd * buffer(1);
                buffer = [buffer(2:end); u];
            end
            tc.verifyEqual(sim.get('y'), y, 'AbsTol', 1e-9);
        end

        function testAdvancingInPiecesGivesSameResult(tc)
            whole = tc.simulate('noiseStd', 0.01, 'plantDelay', 0.013);
            pieces = adrc.Simulator(whole.cfg);
            while ~pieces.isDone()
                pieces.advance(37);
            end
            tc.verifyEqual(pieces.toTable(), whole.toTable());
        end

        function testRelativeDegreeSetsOrder(tc)
            sim = tc.simulate('num', [2 4], 'den', [2 3 1 5]);
            tc.verifyEqual(sim.relativeDegree, 2);
            tc.verifyEqual(sim.order, 2);
            tc.verifyEqual(sim.plantGain, 1);
        end

        function testDisturbanceEstimateConvergesToTrueValue(tc)
            sim = tc.simulate('distType', 'Step', 'distAmp', 3, 'distStart', 4, 'b0', 1);
            f = sim.get('f');
            fhat = sim.get('fhat');
            tc.verifyGreaterThan(abs(f(end)), 0.1);
            tc.verifyEqual(fhat(end), f(end), 'AbsTol', 1e-3);
        end

        function testTotalDisturbanceUndefinedForMismatchedOrder(tc)
            sim = tc.simulate('order', 1, 'T', 1);
            tc.verifyTrue(all(isnan(sim.get('f'))));
        end

        function testLiveUpdate(tc)
            cfg = adrc.Simulator.defaultConfig();
            sim = adrc.Simulator(cfg);
            sim.advance(5000);
            cfg.Tsettle = 0.5;
            cfg.b0 = 2;
            cfg.refAmp = 2;
            cfg.uMax = 20;
            cfg.den = [1 1 1];
            pending = sim.update(cfg);
            tc.verifyEqual(pending, {'den'});
            tc.verifyEqual(sim.cfg.den, [1 7.3 2.1]);
            sim.advance(inf);
            y = sim.get('y');
            tc.verifyEqual(y(5000), 1, 'AbsTol', 1e-3);
            tc.verifyEqual(y(end), 2, 'AbsTol', 1e-3);
            u = sim.get('u');
            tc.verifyGreaterThan(max(u(1:5000)), 20);
            tc.verifyLessThanOrEqual(max(u(5001:end)), 20);
        end

        function testLiveTuningMatchesFreshController(tc)
            % Retuning before the first step must equal starting with that tuning
            fresh = tc.simulate('Tsettle', 0.7, 'kob', 6, 'b0', 2);
            cfg = adrc.Simulator.defaultConfig();
            sim = adrc.Simulator(cfg);
            sim.update(fresh.cfg);
            sim.advance(inf);
            tc.verifyEqual(sim.get('y'), fresh.get('y'), 'AbsTol', 1e-12);
        end

        function testKickIsRejected(tc)
            sim = adrc.Simulator();
            sim.advance(5000);
            sim.kick(5, 0.2);
            sim.advance(inf);
            d = sim.get('d');
            y = sim.get('y');
            tc.verifyEqual(nnz(d), 200);
            tc.verifyGreaterThan(max(abs(y(5001:6000) - 1)), 1e-3);
            tc.verifyEqual(y(end), 1, 'AbsTol', 1e-3);
        end

        function testStepMetrics(tc)
            sim = tc.simulate();
            m = sim.metrics();
            y = sim.get('y');
            settled = round(m.settlingTime / sim.cfg.dt) + 1;
            tc.verifyTrue(all(abs(y(settled:end) - 1) <= 0.02));
            tc.verifyGreaterThan(abs(y(settled - 1) - 1), 0.02);
            tc.verifyEqual(m.overshoot, max(0, max(y) - 1) * 100, 'AbsTol', 1e-9);
            tc.verifyEqual(m.IAE, sum(abs(1 - y)) * 0.001, 'AbsTol', 1e-9);
        end

        function testEveryTrackingDifferentiatorRuns(tc)
            params = {{0.9}, {5}, {1}, {1, 1}, {0, 1, 1.5, 3}};
            methods = {'euler', 'tod', 'ld', 'red', 'intd'};
            for i = 1:numel(methods)
                sim = tc.simulate('tdMethod', methods{i}, 'tdParams', params{i});
                tc.verifyTrue(all(isfinite(sim.get('y'))), methods{i});
            end
        end

        function testDivergenceStopsRun(tc)
            sim = tc.simulate('b0', -1.6, 'T', 60);
            tc.verifyTrue(sim.diverged);
            tc.verifyTrue(sim.isDone());
        end

        function testInvalidConfigurationsRaise(tc)
            bad = {'num', 0; 'den', 1; 'num', [1 0 0]; 'den', [1 0 0 0 0 0]};
            for i = 1:size(bad, 1)
                tc.verifyError(@() tc.simulate(bad{i, :}), 'ADRC:Simulator:Plant');
            end
            bad = {'b0', 0; 'dT', 1e-4; 'uMin', inf; 'plantDelay', -1; 'dt', 0};
            for i = 1:size(bad, 1)
                tc.verifyError(@() tc.simulate(bad{i, :}), 'ADRC:Simulator:Config');
            end
        end
    end
end
