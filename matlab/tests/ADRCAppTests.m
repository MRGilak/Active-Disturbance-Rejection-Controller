classdef ADRCAppTests < matlab.unittest.TestCase

    properties
        app
    end

    methods (TestClassSetup)
        function requireDisplay(tc)
            % uifigure needs a display, which some CI machines do not have
            try
                delete(uifigure('Visible', 'off'));
            catch err
                tc.assumeFail(['Cannot open figures here: ' err.message]);
            end
        end
    end

    methods (TestMethodSetup)
        function openApp(tc)
            tc.app = ADRC_app();
            tc.addTeardown(@() delete(tc.app));
        end
    end

    methods (Test)

        function testRunsInRealTimeAndPauses(tc)
            tc.app.run();
            pause(2);
            tc.app.pause();
            k = tc.app.Sim.k;
            tc.verifyGreaterThan(k, 500);
            tc.verifyLessThan(k, 4000);
            pause(0.3);
            tc.verifyEqual(tc.app.Sim.k, k);
            tc.app.run();
            pause(0.5);
            tc.verifyGreaterThan(tc.app.Sim.k, k);
        end

        function testSettingsApplyDuringRun(tc)
            tc.app.run();
            pause(0.5);
            sim = tc.app.Sim;
            tc.app.setValue('refAmp', 3);
            tc.app.setValue('den', '1 2 3');
            tc.verifySameHandle(tc.app.Sim, sim);
            tc.verifyEqual(sim.cfg.refAmp, 3);
            tc.verifyEqual(sim.cfg.den, [1 7.3 2.1]);
            tc.app.reset();
            tc.verifyEqual(tc.app.Sim.cfg.den, [1 2 3]);
        end

        function testEveryPresetSettles(tc)
            presets = {'Overdamped second order', 'First-order lag', 'Double integrator', ...
                'Lightly damped oscillator', 'Unstable second order', 'DC motor position', ...
                'Third-order lag', 'First-order lag with delay'};
            for i = 1:numel(presets)
                tc.app.setValue('preset', presets{i});
                tc.app.finish();
                y = tc.app.Sim.get('y');
                tc.verifyEqual(y(end), 1, 'AbsTol', 0.02, presets{i});
            end
        end

        function testEveryPlotType(tc)
            tc.app.setPlots({'Output', 'Control input', 'Total disturbance', ...
                'Tracking error', 'Estimation error', 'Output rate', ...
                'Tracking differentiator', 'Input disturbance', 'Measurement', 'Phase portrait'});
            tc.app.addPlot('Custom...', {'y', 'f', 'dy', 'e'});
            tc.app.setValue('tdMethod', 'tod');
            tc.app.finish();
            tc.app.removePlot(1);
            tc.verifyEqual(numel(tc.app.plotNames()), 10);
            tc.app.setPlots({});
            tc.app.finish();
        end

        function testHoldRunKeepsOldResult(tc)
            tc.app.finish();
            held = tc.app.Sim;
            tc.app.holdRun();
            tc.app.setValue('Tsettle', 0.5);
            tc.app.finish();
            tc.verifySameHandle(tc.app.Held, held);
            tc.verifyLessThan(tc.app.Sim.metrics().settlingTime, held.metrics().settlingTime);
            tc.app.holdRun();
            tc.verifyEmpty(tc.app.Held);
        end

        function testConfigurationRoundTrip(tc)
            file = [tempname '.json'];
            tc.addTeardown(@() delete(file));
            tc.app.setValue('Tsettle', 0.7);
            tc.app.setValue('uMaxOn', true);
            tc.app.setValue('uMax', 25);
            tc.app.setValue('tdMethod', 'red');
            tc.app.setValue('td2', 4);
            tc.app.setValue('distType', 'Sine');
            tc.app.setPlots({'Phase portrait', 'Tracking error'});
            tc.app.addPlot('Custom...', {'u', 'd'});
            tc.app.saveConfig(file);

            other = ADRC_app();
            tc.addTeardown(@() delete(other));
            other.loadConfig(file);
            tc.verifyEqual(other.Sim.cfg, tc.app.Sim.cfg);
            tc.verifyEqual(other.plotNames(), tc.app.plotNames());
        end

        function testInvalidInputIsReportedAndRecoverable(tc)
            before = tc.app.Sim;
            for value = {'1 x 2', '', '5', '0 0 0'}
                tc.app.setValue('den', value{1});
                tc.app.run();
                tc.verifyFalse(tc.app.isRunning);
                tc.verifySameHandle(tc.app.Sim, before);
            end
            tc.app.setValue('den', '[1, 3, 2]');
            tc.app.finish();
            tc.verifyTrue(tc.app.Sim.isDone());
            tc.verifyEqual(tc.app.Sim.cfg.den, [1 3 2]);
        end

        function testDivergenceIsHandled(tc)
            tc.app.setValue('b0', -1.6);
            tc.app.setValue('T', 60);
            tc.app.finish();
            tc.verifyTrue(tc.app.Sim.diverged);
        end

        function testClosingWhileRunningStopsTimer(tc)
            tc.app.run();
            pause(0.3);
            before = numel(timerfindall('Name', 'ADRC_app'));
            close(tc.app.UIFigure);
            pause(0.3);
            tc.verifyEqual(numel(timerfindall('Name', 'ADRC_app')), before - 1);
        end
    end
end
