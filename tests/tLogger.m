classdef tLogger < PhxTestCase
%tLogger Tests of when phx.Logger takes its samples.
%
%   A Logger samples on the grid n/Frequency, each sample at the simulation
%   step nearest to its grid point. These tests pin that contract down for
%   a recording frequency equal to, below, above and incommensurate with
%   the step rate, and for irregular steps, and the empty arrays before the
%   first sample. The bodies are headless, so only the engine is needed.
%
%   See also phx.Logger

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant, Access = private)
        Dt = 1/200      % simulation step of the regular runs
    end

    properties (TestParameter)
        % Recording frequency (multiples of the step rate), rows logged in
        % 300 steps, steps between two rows
        Rate = struct("atStepRate", [1 300 1], "halfStepRate", [0.5 150 2], ...
            "aboveStepRate", [5 300 1])
    end

    methods (TestClassSetup)
        function engineIsPresent(tc)
            tc.requireEngine;
        end
    end

    methods (Test, TestTags = {'Engine'})
        function regularStepsAreSampledEvenly(tc, Rate)
            % 300 steps logged at the step rate give one row per step, at
            % half of it every other step, and above it again every step.
            % The step time and the sample time are separate float sums;
            % they must not have to match bit for bit
            [frequency, rows, every] = deal(Rate(1), Rate(2), Rate(3));
            lg = tc.logSubsteps(frequency/tc.Dt);
            tc.verifyNumElements(lg.Time, rows);
            tc.verifyEqual(diff(lg.Time), repmat(every*tc.Dt, rows - 1, 1), "AbsTol", 1e-9);
        end

        function longStepLeavesNoBacklog(tc)
            % After a step far longer than the recording period, sampling
            % goes on at the recording frequency instead of catching up
            [lg, sim] = tc.makeLogger(10);
            sim.step(0.01);
            sim.step(1);
            for i = 1:20
                sim.step(0.01);
            end
            after = lg.Time(lg.Time > 1);
            tc.verifyGreaterThanOrEqual(diff(after), 0.09);
        end

        function midStepGridPointIsTakenOnce(tc)
            % At 10 Hz steps and 20/3 Hz recording every other grid point
            % (0.15, 0.45, ...) lies exactly mid-step; each is taken once,
            % so 52 steps (last at 5.1 s) give the grid points 0 to 34
            [lg, sim] = tc.makeLogger(20/3);
            for i = 1:52
                sim.step(0.1);
            end
            tc.verifyNumElements(lg.Time, 35);
        end

        function noSamplesGiveEmptyArrays(tc)
            % Before the first sample Time, Data and the channels are empty
            % with their widths: one column of time, three per vector
            b = tc.spawnBody([0 0 1]);
            lg = phx.Logger(b, "Parameters", ["Position" "LinearVelocity"]);
            tc.verifySize(lg.Time, [0 1]);
            tc.verifySize(lg.Data, [0 6]);
            tc.verifySize(lg.getChannel(2), [0 3]);
        end
    end

    methods (Access = private)
        function [lg, sim] = makeLogger(tc, frequency)
            % Falling body logged at the given frequency, in a simulation
            % deleted at teardown
            b = tc.spawnBody([0 0 50]);
            lg = phx.Logger(b, "Parameters", "Position", "Frequency", frequency);
            sim = phx.Simulation(b);
            tc.addTeardown(@() delete(sim));
        end

        function lg = logSubsteps(tc, frequency)
            % 300 steps of Dt, taken as 30 steps of 10 substeps each
            [lg, sim] = tc.makeLogger(frequency);
            for i = 1:30
                sim.step(10*tc.Dt, 10, -1);
            end
        end
    end
end
