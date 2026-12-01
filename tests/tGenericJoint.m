classdef tGenericJoint < PhxTestCase
%tGenericJoint Integration tests of the generic 6-DOF joint (MEX).
%
%   These pin down what phx.GenericJoint adds to the engine's generic joint:
%   the all-zero default limits make a bare joint rigid, the six rows of
%   LinearLimits and AngularLimits reach the engine as given (an axis with
%   both limits equal is locked at that value, a free angular axis swings as
%   a hinge and stops at its limit), they write through to a running
%   simulation, and they act in the joint frames. What the limits mean in
%   the engine - free, locked, bounded, the right-handed sense of the
%   angular ones - is in tEngineProtocol.
%
%   Only what is specific to this joint lives here; what it shares with the
%   rest of the family - the joint frame properties inherited from
%   phx.base.Joint, the reaction feedback and holding two bodies together -
%   is in tJointContract.
%
%   See also phx.GenericJoint, phx.base.Joint, tJointContract

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant, Access = private)
        G = 9.81
        % Every axis free, i.e. the opposite of the all-locked default
        FREE = {"LinearLimits", repmat([-Inf Inf], 3, 1), "AngularLimits", repmat([-Inf Inf], 3, 1)}
    end

    methods (TestClassSetup)
        function engineIsPresent(tc)
            tc.requireEngine;
        end
    end

    methods (Test, TestTags = {'Engine'})
        function equalLimitsLockTheAxisAtThatValue(tc)
            [~, b, ~, sim] = tc.scene(...
                "LinearLimits", [0 0; 0 0; -0.3 -0.3], ...
                "AngularLimits", [0 0; 0 0; 0.3 0.3]);
            sim.step(1, 1000, -1);
            tc.verifyEqual(b.Position(3), -0.3, "AbsTol", 1e-3);
            tc.verifyEqual(b.EulerAngles(3), 0.3, "AbsTol", 1e-3);
        end

        function angularRowActsAsAHingeWithAStop(tc)
            % Pivot at the origin, bob one metre away, the rotation about +X
            % bounded to [-0.2 1.5]: the arm swings down under gravity, the
            % joint keeping it on its circle, and comes to rest against the
            % lower stop.
            [~, b, ~, sim] = tc.pendulum(...
                "AngularLimits", [-0.2 1.5; 0 0; 0 0]);
            sim.step(0.4, 400, -1);
            p = b.Position;
            tc.verifyEqual(norm(p), 1, "AbsTol", 1e-3, "The pivot must hold.");
            tc.verifyEqual(p(1), 0, "AbsTol", 1e-3, "The swing must stay in the Y-Z plane.");
            tc.verifyGreaterThan(atan2(-p(3), p(2)), 0.1, "The arm should have swung down.");
            sim.step(2.6, 2600, -1);
            p = b.Position;
            tc.verifyEqual(atan2(-p(3), p(2)), 0.2, "AbsTol", 0.02, "On the lower stop.");
        end

        function limitsSetDuringTheRunTakeEffect(tc)
            % Rigid with the default (all-zero) limits, the joint lets the
            % body drop onto a stop opened mid-run, moves with the stop, and
            % lets go when freed
            [~, b, j, sim] = tc.scene();
            sim.step(0.5, 250, -1);
            tc.verifyEqual(b.Position, [0 0 0], "AbsTol", 1e-3, ...
                "A joint with the default limits must hold the body rigidly.");
            tc.verifyEqual(b.EulerAngles, [0 0 0], "AbsTol", 1e-3);

            j.LinearLimits(3, 1) = -0.3;
            sim.step(1, 500, -1);
            tc.verifyEqual(b.Position(3), -0.3, "AbsTol", 2e-3, ...
                "The stop opened during the run did not take effect.");

            j.LinearLimits(3, 1) = -0.5;
            sim.step(1, 500, -1);
            tc.verifyEqual(b.Position(3), -0.5, "AbsTol", 2e-3);

            set(j, tc.FREE{:});
            sim.step(0.5, 250, -1);
            tc.verifyLessThan(b.Position(3), -1, "The freed body did not fall.");
        end

        function rotatedJointFrameRotatesTheConstrainedAxes(tc)
            % Turn the joint frame 90 deg about Y so that its X axis points
            % along world -Z; the freed axis then lets the body sink.
            [~, b, ~, sim] = tc.scene(...
                "EulerAnglesA", [0 pi/2 0], "EulerAnglesB", [0 pi/2 0], ...
                "LinearLimits", [0 0.5; 0 0; 0 0]);
            sim.step(1, 1000, -1);
            tc.verifyEqual(b.Position(3), -0.5, "AbsTol", 0.02);
            tc.verifyEqual(b.Position(1:2), [0 0], "AbsTol", 1e-3);
        end

    end

    methods (Access = private)
        function b = cube(tc, position, type)
            arguments
                tc
                position (1, 3) double
                type (1, 1) string = "dynamic"
            end
            b = tc.spawnBody(position, "Type", type, ...
                "Shape", {"Box", "Size", [0.2 0.2 0.2]});
        end

        function [a, b, j, sim] = scene(tc, varargin)
            % Static anchor and a dynamic body, both at the origin
            a = tc.cube([0 0 0], "static");
            b = tc.cube([0 0 0]);
            j = phx.GenericJoint(a, b, varargin{:});
            sim = phx.Simulation([a b], "Gravity", [0 0 -tc.G]);
            tc.addTeardown(@() delete(sim));
        end

        function [a, b, j, sim] = pendulum(tc, varargin)
            % Pivot at the world origin, bob one metre away along +Y
            a = tc.cube([0 0 0], "static");
            b = tc.cube([0 1 0]);
            j = phx.GenericJoint(a, b, "PointA", [0 0 0], "PointB", [0 -1 0], varargin{:});
            sim = phx.Simulation([a b], "Gravity", [0 0 -tc.G]);
            tc.addTeardown(@() delete(sim));
        end
    end

end
