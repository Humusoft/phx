classdef tForceApplication < PhxTestCase
%tForceApplication Frames of the forces and torques applied to phx.Body.
%
%   applyForce and applyTorque take their vectors and points in the body
%   frame unless told otherwise: a local vector is rotated into world axes
%   (the body's position does not enter it), and a global point is an
%   absolute world point, the moment taken about the body. The engine does
%   the conversion (tEngineProtocol checks it there); these cases check
%   that the defaults and flags of the methods reach it as documented.
%
%   Every case applies a single known force/torque to a 1 kg cube, far
%   from the origin and turned, for one short step with gravity off, then
%   checks the resulting velocity against the analytic impulse dv = F*dt/m
%   (and dw = tau*dt/I). The expected values are derived from the body's
%   own Mass/Inertia so the test targets the application, not the
%   mass/inertia computation (see tShapeMass). The cases are a table; the
%   name of each row becomes the name of its test.
%
%   A test of its own checks the persistent loads AppliedForce and
%   AppliedTorque: they act in every step, in the body frame, until changed.
%   Another reads the accelerations they cause (LinearAcceleration,
%   AngularAcceleration).
%
%   See also phx.Body, tSimulation, tShapeMass

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant)
        Dt = 0.01           % single-substep interval
        Far = [100 0 0]     % body placed far from the origin
        Spin = [0 0 pi/2]   % +90 deg about z: local x -> world y
    end

    properties (TestParameter)
        Case = tForceApplication.cases
    end

    methods (TestClassSetup)
        function engineIsPresent(tc)
            tc.requireEngine;
        end
    end

    methods (Test, TestTags = {'Engine'})
        function impulseMatchesTheAnalyticValue(tc, Case)
            b = tc.spawnBody(Case.Position, "EulerAngles", Case.EulerAngles, ...
                "Shape", {"Box", "Size", [0.2 0.2 0.2]}, "Density", 125);
            m = b.Mass;
            I = b.Inertia;
            sim = phx.Simulation(b, "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));

            % Only the arguments a case gives are passed, so that the others
            % take their defaults
            if isempty(Case.Torque)
                args = {Case.Force};
                if ~isempty(Case.Point)
                    args{end+1} = Case.Point;
                end
                if ~isempty(Case.LocalVector)
                    args = [args {Case.LocalVector, Case.LocalPoint}];
                end
                b.applyForce(args{:});
            else
                args = {Case.Torque};
                if ~isempty(Case.LocalVector)
                    args{end+1} = Case.LocalVector;
                end
                b.applyTorque(args{:});
            end
            sim.step(tc.Dt, 1, -1);

            if ~isempty(Case.LinearVelocity)
                tc.verifyEqual(b.LinearVelocity, Case.LinearVelocity(m, I), ...
                    "AbsTol", Case.Tolerance);
            end
            if ~isempty(Case.AngularVelocity)
                tc.verifyEqual(b.AngularVelocity, Case.AngularVelocity(m, I), ...
                    "AbsTol", Case.Tolerance);
            end
        end
    end

    methods (Test, TestTags = {'Engine'})
        function appliedForcePersistsUntilChanged(tc)
            % Body.AppliedForce/AppliedTorque act in every step until
            % changed, in the body frame. Set before the simulation exists,
            % they reach the engine body as it is created.
            b = tc.spawnBody(tc.Far, "EulerAngles", tc.Spin, ...
                "Shape", {"Box", "Size", [0.2 0.2 0.2]}, "Density", 125);
            b.AppliedForce = [2 0 0];        % local x = world y
            b.AppliedTorque = [0 0 0.001];
            m = b.Mass;
            I = b.Inertia;
            sim = phx.Simulation(b, "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.5, 50, -1);
            tc.verifyEqual(b.AngularVelocity, [0 0 0.001/I(3)*0.5], "AbsTol", 1e-5);
            % The force turns with the body, which has turned a little
            tc.verifyEqual(norm(b.LinearVelocity), 2/m*0.5, "RelTol", 1e-3);

            b.AppliedForce = [0 0 0];
            b.AppliedTorque = [0 0 0];
            v = b.LinearVelocity;
            w = b.AngularVelocity;
            sim.step(0.5, 50, -1);
            tc.verifyEqual(b.LinearVelocity, v, "AbsTol", 1e-9, "A zero force stops the load.");
            tc.verifyEqual(b.AngularVelocity, w, "AbsTol", 1e-9);
        end

        function rowsAreSeveralForcesAtOnce(tc)
            % applyForce and applyTorque take one force (torque) per row:
            % two opposite forces at opposite points make a pure couple,
            % two torques add up.
            b = tc.spawnBody([0 0 0], "Shape", {"Box", "Size", [0.2 0.2 0.2]}, "Density", 125);
            I = b.Inertia;
            sim = phx.Simulation(b, "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));

            b.applyForce([0 1 0; 0 -1 0], [1 0 0; -1 0 0]);
            b.applyTorque([0 0 0.5; 0 0 0.5]);
            sim.step(tc.Dt, 1, -1);
            tc.verifyEqual(b.LinearVelocity, [0 0 0], "AbsTol", 1e-9, "The forces cancel.");
            tc.verifyEqual(b.AngularVelocity, [0 0 (2 + 1)/I(3)*tc.Dt], "AbsTol", 1e-6);
        end

        function accelerationsFollowTheLoads(tc)
            % LinearAcceleration and AngularAcceleration are F/m and M/I
            % over the last step, in world axes; gravity counts, so a free
            % body reads it. Before any step they are zero.
            b = tc.spawnBody(tc.Far, "Shape", {"Box", "Size", [0.2 0.2 0.2]}, "Density", 125);
            b.AppliedForce = [2 0 0];
            b.AppliedTorque = [0 0 0.001];
            m = b.Mass;
            I = b.Inertia;
            sim = phx.Simulation(b, "Gravity", [0 0 -9.81]);
            tc.addTeardown(@() delete(sim));
            tc.verifyEqual(b.LinearAcceleration, [0 0 0]);

            sim.step(tc.Dt, 1, -1);
            tc.verifyEqual(b.LinearAcceleration, [2/m 0 -9.81], "AbsTol", 1e-4);
            tc.verifyEqual(b.AngularAcceleration, [0 0 0.001/I(3)], "RelTol", 1e-4);
        end
    end

    methods (Static, Access = private)
        function s = cases()
            % One row per application case. LinearVelocity/AngularVelocity are
            % the analytic result as a function of the body's own mass and
            % inertia; an empty one is not checked.
            dt = tForceApplication.Dt;
            far = tForceApplication.Far;
            spin = tForceApplication.Spin;
            row = @tForceApplication.makeCase;

            % The body is spun +90 deg about z, so local x is world y.

            % A force alone is local by default: local +x pushes along world
            % +y, and the position of the body does not enter it.
            s.forceIsLocalByDefault = row("Force", [10 0 0], ...
                "LinearVelocity", @(m, I) [0 10/m*dt 0]);

            % A point alone is local by default: 0.5 m along local x is
            % 0.5 m along world y, so a force up gives the moment
            % [0 0.5 0] x [0 0 10] = [5 0 0] in world axes.
            s.pointIsLocalByDefault = row("Force", [0 0 10], "Point", [0.5 0 0], ...
                "LinearVelocity", @(m, I) [0 0 10/m*dt], ...
                "AngularVelocity", @(m, I) [5/I(1)*dt 0 0], "Tolerance", 1e-3);

            % A world force stays in world axes on the turned body.
            s.worldForceStaysInWorldAxes = row("Force", [0 10 0], "Point", [0 0 0], ...
                "LocalVector", false, "LocalPoint", true, ...
                "LinearVelocity", @(m, I) [0 10/m*dt 0]);

            % A global point is an absolute world point: 0.5 m in +x of the
            % centre of the body at x = 100 is [100.5 0 0], and the moment
            % is taken about the centre, [0.5 0 0] x [0 0 10] = [0 -5 0].
            s.globalPointIsAbsolute = row("Force", [0 0 10], "Point", far + [0.5 0 0], ...
                "LocalVector", false, "LocalPoint", false, ...
                "AngularVelocity", @(m, I) [0 -5/I(2)*dt 0], "Tolerance", 1e-3);

            % A torque alone is local by default: about local +x is about
            % world +y.
            s.torqueIsLocalByDefault = row("Torque", [5 0 0], ...
                "AngularVelocity", @(m, I) [0 5/I(2)*dt 0], "Tolerance", 1e-3);

            for name = string(fieldnames(s))'
                s.(name).Position = far;
                s.(name).EulerAngles = spin;
            end
        end

        function c = makeCase(Options)
            arguments
                Options.Position (1, 3) double = [0 0 0]
                Options.EulerAngles (1, 3) double = [0 0 0]
                Options.Force (1, 3) double = [0 0 0]
                Options.Torque double = []
                Options.Point double = []           % empty: not passed
                Options.LocalVector logical = []    % empty: the flags not passed
                Options.LocalPoint logical = []
                Options.LinearVelocity = []
                Options.AngularVelocity = []
                Options.Tolerance (1, 1) double = 1e-4
            end
            c = Options;
        end
    end

end
