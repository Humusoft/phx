classdef tResistance < PhxTestCase
%tResistance Tests for phx.Resistance.
%
%   The engine tests pin down the drag law: on each world axis
%   F = -sign(v)*(f(1) + f(2)*|v| + f(3)*v^2 + ...), v the velocity of the
%   body relative to an environment that moves with
%   EnvironmentLinearVelocity and turns, by the right-hand rule, with
%   EnvironmentAngularVelocity about EnvironmentOrigin. Each case gives a
%   body a velocity in a world without gravity and reads the impulse of one
%   step.
%
%   EnvironmentVelocity and EnvironmentTwist are the former names of
%   EnvironmentLinearVelocity and EnvironmentAngularVelocity. They still
%   read and write the new properties, with the warning
%   phx:Resistance:renamedProperty, until they are removed; those tests
%   need neither the engine nor graphics.
%
%   See also phx.Resistance

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (TestParameter)
        renamed = struct( ...
            "velocity", {{"EnvironmentVelocity", "EnvironmentLinearVelocity"}}, ...
            "twist", {{"EnvironmentTwist", "EnvironmentAngularVelocity"}})
    end

    methods (Test)
        function formerNameWarnsAndWritesTheNewProperty(tc, renamed)
            [oldName, newName] = renamed{:};
            r = tc.makeResistance;
            tc.verifyWarning(@() set(r, oldName, [1 2 3]), "phx:Resistance:renamedProperty");
            tc.verifyEqual(r.(newName), [1 2 3]);
        end

        function formerNameWarnsAndReadsTheNewProperty(tc, renamed)
            [oldName, newName] = renamed{:};
            r = tc.makeResistance;
            r.(newName) = [4 5 6];
            value = tc.verifyWarning(@() r.(oldName), "phx:Resistance:renamedProperty");
            tc.verifyEqual(value, [4 5 6]);
        end

        function formerNameWarnsInTheConstructor(tc, renamed)
            [oldName, newName] = renamed{:};
            b = tc.spawnBody([0 0 0]);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(b));
            r = tc.verifyWarning(@() phx.Resistance(b, oldName, [0 0 1]), ...
                "phx:Resistance:renamedProperty");
            tc.verifyEqual(r.(newName), [0 0 1]);
        end

        function newNamesDoNotWarn(tc)
            b = tc.spawnBody([0 0 0]);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(b));
            tc.verifyWarningFree(@() phx.Resistance(b, ...
                "EnvironmentLinearVelocity", [1 0 0], "EnvironmentAngularVelocity", [0 0 1]));
        end
    end

    methods (Test, TestTags = {'Engine'})
        function dragFollowsThePowersOfTheRelativeSpeed(tc)
            % Each axis on its own: 2 m/s along x meets 0.5 + 1*2 + 0.25*4,
            % -1 m/s along y pushes back with 0.5 + 1 + 0.25, and an axis at
            % rest feels nothing (not even the constant term)
            F = tc.dragForce([0 0 0], [2 -1 0], "VelocityFactors", [0.5 1 0.25]);
            tc.verifyEqual(F, [-3.5 1.75 0], "AbsTol", 1e-4);
        end

        function dragIsRelativeToTheMovingEnvironment(tc)
            % A body moving with the environment feels nothing; at rest in
            % it, it is dragged along
            factors = {"VelocityFactors", [0 2]};
            F = tc.dragForce([0 0 0], [1 0 0], factors{:}, "EnvironmentLinearVelocity", [1 0 0]);
            tc.verifyEqual(F, [0 0 0], "AbsTol", 1e-4, "Moving with it");
            F = tc.dragForce([0 0 0], [0 0 0], factors{:}, "EnvironmentLinearVelocity", [0 0 -3]);
            tc.verifyEqual(F, [0 0 -6], "AbsTol", 1e-4, "At rest in a downdraught");
        end

        function environmentTurnsByTheRightHandRule(tc)
            % An environment turning at 1 rad/s about z through [1 0 0]
            % moves at [0 1 0] at the point [2 0 0], one metre out along x:
            % a body at rest there is dragged along +y
            F = tc.dragForce([2 0 0], [0 0 0], "VelocityFactors", [0 2], ...
                "EnvironmentAngularVelocity", [0 0 1], "EnvironmentOrigin", [1 0 0]);
            tc.verifyEqual(F, [0 2 0], "AbsTol", 1e-4);
        end
    end

    methods (Access = private)
        function F = dragForce(tc, position, velocity, varargin)
            % The force a Resistance with the given options puts on a 2 kg
            % body at the position and velocity, read off the change of
            % its velocity in one step without gravity (the engine's float
            % velocities make it good to about 1e-5 N)
            tc.requireEngine;
            m = 2;
            dt = 0.01;
            b = tc.spawnBody(position, "Mass", m);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(b));
            phx.Resistance(b, varargin{:});
            sim = phx.Simulation(b, "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));
            b.LinearVelocity = velocity;
            sim.step(dt, 1, -1);
            F = (b.LinearVelocity - velocity)*m/dt;
        end

        function r = makeResistance(tc)
            b = tc.spawnBody([0 0 0]);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(b));
            r = phx.Resistance(b);
        end
    end
end
