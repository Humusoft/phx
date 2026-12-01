classdef tJointFrames < PhxTestCase
%tJointFrames Regression tests for the joint-frame coincidence rule.
%
%   A joint keeps its two joint frames (TransformA on body A, TransformB on
%   body B) in coincidence, except for the degrees of freedom it leaves
%   free. These tests pin down the two halves of that documented rule, which
%   is what tells a user how to choose PointA/PointB:
%     * a mismatch in a FREE direction is inert - it only shifts the zero of
%       that degree of freedom. On a prismatic or cylindrical joint an offset
%       along the sliding axis therefore changes nothing observable, and on a
%       cylindrical joint neither does a roll about it.
%     * a mismatch in a CONSTRAINED direction is not an error - the solver
%       pulls the bodies together over the following steps (gradually, not
%       as a teleport in the first substep).
%
%   The axis convention is pinned down here as well: the free axis of a joint
%   is the Z axis of its joint frames, so AxisA/AxisB turn the slide. The
%   property-level round trip of AxisA/AxisB lives in tJointContract; that a
%   slider is held in every direction but its axis, and the two free degrees
%   of freedom of a cylindrical joint, are in tEngineProtocol.
%
%   All bodies are created without graphics ([] axes), so only the engine is
%   needed. The scene is a static column with a platform sliding along it on
%   a vertical prismatic or cylindrical joint (sliding axis = local Z of the
%   joint frames, which is world Z for the untouched default frames).
%
%   See also phx.base.Joint, phx.PrismaticJoint, phx.CylindricalJoint,
%   phx.FixedJoint, tJointContract

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant)
        Dt = 0.005          % substep size
        ZColumn = 1.5       % centre height of the static column
        ZStart = 0.5        % initial height of the platform
        Skew = 0.4          % frame mismatch used by the pull test
    end

    properties (TestParameter)
        % The joints with a free translation along their axis
        SlideJoint = struct("prismatic", @phx.PrismaticJoint, ...
            "cylindrical", @phx.CylindricalJoint)
    end

    methods (TestClassSetup)
        function engineIsPresent(tc)
            tc.requireEngine;
        end
    end

    methods (Test, TestTags = {'Engine'})
        function freeAxisOffsetIsInert(tc, SlideJoint)
            % An offset ALONG the sliding axis only shifts the zero of the
            % free translation: a consistent PointA and a plain [0 0 0] must
            % put the platform in exactly the same place. The axis is free
            % indeed: the platform falls freely from ZStart.
            consistent = tc.slide(SlideJoint, [0 0 tc.ZStart - tc.ZColumn]);
            zeroed     = tc.slide(SlideJoint, [0 0 0]);
            tc.verifyEqual(zeroed, consistent, "AbsTol", 1e-6);
            tc.verifyEqual(consistent(3), tc.ZStart - 0.5*9.81*1^2, "AbsTol", 0.05, ...
                "The platform does not fall freely along the sliding axis.");
            tc.verifyEqual(consistent(1:2), [0 0], "AbsTol", 1e-6);
        end

        function constrainedOffsetIsPulledOverGradually(tc, SlideJoint)
            % An offset PERPENDICULAR to the sliding axis is enforced: the
            % platform ends up displaced by that offset in y. The recovery
            % is a pull over several steps, not a teleport in the first
            % substep - a scene built with inconsistent frames drifts into
            % place rather than exploding.
            [column, platform] = tc.buildSlide(SlideJoint, [0 tc.Skew tc.ZStart - tc.ZColumn]);
            tc.addTeardown(@() delete([column platform]));
            sim = phx.Simulation([column platform]);
            tc.addTeardown(@() delete(sim));

            sim.step(tc.Dt, 1, -1);
            tc.verifyGreaterThan(platform.Position(2), 0);
            tc.verifyLessThan(platform.Position(2), 0.75*tc.Skew, ...
                "The offset was closed in a single substep.");

            sim.step(1 - tc.Dt, round(1/tc.Dt) - 1, -1);
            tc.verifyEqual(platform.Position(2), tc.Skew, "AbsTol", 0.02);
        end

        function slidingAxisFollowsAxisAAndAxisB(tc, SlideJoint)
            % Convention regression: setting the joint axis to world X must
            % turn the vertical slide into a horizontal one - the platform is
            % then held against gravity and travels along x under a push.
            column = phx.Body([], "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [0.25 0.25 0.25]});
            platform = phx.Body([], "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [0.4 0.4 0.4]}, "Density", 200);
            tc.addTeardown(@() delete([column platform]));

            SlideJoint(column, platform, "AxisA", [1 0 0], "AxisB", [1 0 0]);

            % A gentle push, and only a short travel - a platform driven far
            % from the anchor measures the softness of the solver rather than
            % the direction of the sliding axis.
            sim = phx.Simulation([column platform]);
            for k = 1:100
                platform.applyForce([20 0 0], [0 0 0], false, true);
                sim.step(tc.Dt, 1, -1);
            end
            p = platform.Position;
            delete(sim);

            tc.verifyGreaterThan(p(1), 0.05, ...
                "The platform must travel along the requested sliding axis.");
            % Free fall over the same 0.5 s would be more than a metre, so this
            % bound still tells "held by the joint" from "sliding downwards".
            tc.verifyEqual(p(2:3), [0 0], "AbsTol", 0.02, ...
                "Gravity must be carried by the joint, not leak into a slide.");
        end

        function cylindricalRollIsNotTwistedIntoLine(tc)
            % The rotation about the axis of a cylindrical joint is free, so
            % a frame rolled about it only shifts the zero of that rotation -
            % unlike a prismatic joint, which would twist the body by the
            % mismatch
            cube = {"Shape", {"Box", "Size", [0.2 0.2 0.2]}};
            a = phx.Body([], "Type", "static", cube{:});
            b = phx.Body([], cube{:});
            tc.addTeardown(@() delete([a b]));
            phx.CylindricalJoint(a, b, "EulerAnglesB", [0 0 0.7]);
            sim = phx.Simulation([a b], "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));

            sim.step(1, 1/tc.Dt, -1);

            tc.verifyEqual(b.EulerAngles, [0 0 0], "AbsTol", 1e-6);
            tc.verifyEqual(b.Position, [0 0 0], "AbsTol", 1e-6);
        end

        function fixedJointLeavesNoFreeDirection(tc)
            % The counterpart: a fixed joint has no free degree of freedom,
            % so an offset in ANY direction is pulled out - here the body is
            % dragged from z = 1 down onto the frame of the static anchor.
            anchor = phx.Body([], "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [0.4 0.4 0.4]});
            block = phx.Body([], "Position", [0 0 1], ...
                "Shape", {"Box", "Size", [0.4 0.4 0.4]}, "Density", 200);
            tc.addTeardown(@() delete([anchor block]));

            phx.FixedJoint(anchor, block, "PointA", [0 0 0], "PointB", [0 0 0]);

            sim = phx.Simulation([anchor block]);
            sim.step(1, 200, -1);
            p = block.Position;
            delete(sim);

            tc.verifyEqual(p, [0 0 0], "AbsTol", 0.02);
        end
    end

    methods (Access = private)
        function p = slide(tc, makeJoint, pointA)
            % Build the slide with the given joint and PointA, run it for
            % 1 s, return the platform position.
            [column, platform] = tc.buildSlide(makeJoint, pointA);
            sim = phx.Simulation([column platform]);
            sim.step(1, round(1/tc.Dt), -1);
            p = platform.Position;
            delete(sim);
            delete([column platform]);
        end

        function [column, platform] = buildSlide(tc, makeJoint, pointA)
            column = phx.Body([], "Type", "static", "Position", [0 0 tc.ZColumn], ...
                "Shape", {"Box", "Size", [0.25 0.25 3]});
            platform = phx.Body([], "Position", [0 0 tc.ZStart], ...
                "Shape", {"Box", "Size", [1.1 1.1 0.1]}, "Density", 200);

            % Sliding axis = local Z of both joint frames, i.e. the default.
            makeJoint(column, platform, "PointA", pointA, "PointB", [0 0 0]);
        end
    end

end
