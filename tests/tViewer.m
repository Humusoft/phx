classdef tViewer < PhxTestCase
%tViewer Tests for phx.extra.Viewer.
%
%   The standard views of basicView: the home view and the six basic views
%   by name or by number, cycling through them, and the error of an unknown
%   view. The viewer is attached to axes in an invisible figure; no
%   simulation is needed.
%
%   See also phx.extra.Viewer

%   Copyright 2026 HUMUSOFT s.r.o.

    properties
        Viewer
    end

    properties (TestParameter)
        % The direction from the target to the camera of each basic view
        view = struct("front", {{1, [0 -1 0]}}, "right", {{2, [1 0 0]}}, ...
            "back", {{3, [0 1 0]}}, "left", {{4, [-1 0 0]}}, ...
            "top", {{5, [0 0 1]}}, "bottom", {{6, [0 0 -1]}})
    end

    methods (TestMethodSetup)
        function setup(tc)
            tc.Viewer = phx.extra.Viewer(tc.prepareAxes);
        end
    end

    methods (Test, TestTags = {'Graphics'})
        function basicViewSelectsAViewById(tc, view)
            v = tc.Viewer;
            target = v.CameraTarget;
            distance = norm(v.CameraPosition - target);
            v.basicView(view{1});
            tc.verifyEqual(v.CameraTarget, target, "AbsTol", 1e-12);
            tc.verifyEqual(v.CameraPosition - target, distance*view{2}, "AbsTol", 1e-9);
        end

        function basicViewZeroIsTheHomeView(tc)
            v = tc.Viewer;
            v.basicView(5);
            v.basicView(0);
            tc.verifyEqual(v.CameraPosition, v.DefaultCameraPosition, "AbsTol", 1e-12);
            tc.verifyEqual(v.CameraTarget, v.DefaultCameraTarget, "AbsTol", 1e-12);
        end

        function basicViewCyclesThroughTheViews(tc)
            % "next" after the last view comes back to the first, "previous"
            % before the first goes to the last
            v = tc.Viewer;
            v.basicView(6);
            v.basicView("next");
            tc.verifyDirection([0 -1 0]);
            v.basicView("previous");
            tc.verifyDirection([0 0 -1]);
        end

        function basicViewRejectsAnUnknownView(tc)
            v = tc.Viewer;
            tc.verifyError(@() v.basicView(7), "phx:Viewer:badView");
            tc.verifyError(@() v.basicView(1.5), "phx:Viewer:badView");
            tc.verifyError(@() v.basicView("sideways"), "phx:Viewer:badView");
        end
    end

    methods (Access = private)
        function verifyDirection(tc, direction)
            % The camera looks at the target from the given direction
            v = tc.Viewer;
            d = v.CameraPosition - v.CameraTarget;
            tc.verifyEqual(d/norm(d), direction, "AbsTol", 1e-9);
        end
    end
end
