classdef tCamera < PhxTestCase
%tCamera Tests for the tracking lag and the video recording of phx.Camera.
%
%   TrackingLag is a first-order lag in simulation seconds, whatever the
%   number of substeps between redraws. A camera with a RecordFile writes
%   one MPEG-4 file per simulation: the file is finished when the
%   simulation or the camera is deleted, and a later simulation with the
%   same camera writes it anew. The scenes redraw on every substep
%   (RedrawMode "full") unless a test says otherwise, so the number of
%   frames follows from the simulated time and RecordFPS.
%
%   See also phx.Camera

%   Copyright 2026 HUMUSOFT s.r.o.

    properties
        Ax
        Ball
        File
    end

    methods (TestMethodSetup)
        function setup(tc)
            tc.requireEngine;
            tc.Ax = tc.prepareAxes;
            tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            tc.Ball = tc.spawnBodyOn(tc.Ax, [0.6 -0.5 2]);
            tc.File = fullfile(tc.tempFolder, "camera.mp4");
        end
    end

    methods (Test, TestTags = {'Graphics', 'Engine'})
        function trackingLagIsInSimulationSeconds(tc)
            % A body moving at 1 m/s: the camera target trails it by the
            % first-order lag sampled at the redraws, the same lag whether
            % the scene redraws on every substep or on every tenth
            lag = 0.5;
            for redrawStep = [1 10]
                ax = tc.prepareAxes;
                viewpoint = phx.Body(ax, "Type", "static", "Position", [0 -5 2], "Collisions", false);
                body = phx.Body(ax, "Type", "kinematic", "Collisions", false);
                body.LinearVelocity = [1 0 0];
                phx.Camera(viewpoint, body, "TrackingLag", lag, "Viewer", ax);
                sim = phx.Simulation(ax, "RedrawMode", "full", "Gravity", [0 0 0]);
                tc.addTeardown(@() PhxTestCase.deleteIfValid(sim));
                for k = 1:40
                    sim.step(0.1, 10, redrawStep);   % 4 s in 10 ms substeps
                end
                h = 0.01*redrawStep;                 % time between redraws
                expected = h*exp(-h/lag)/(1 - exp(-h/lag));
                tc.verifyEqual(body.Position(1) - ax.CameraTarget(1), expected, "AbsTol", 2e-3, ...
                    sprintf("Redraw every %d substeps", redrawStep));
                delete(sim);
            end
        end

        function deletingTheSimulationFinishesTheFile(tc)
            tc.recordingCamera;
            tc.runFor(1);
            tc.verifyFrames(30);
        end

        function aNextSimulationWritesTheFileAnew(tc)
            tc.recordingCamera;
            tc.runFor(1);
            tc.runFor(0.5);
            tc.verifyFrames(15);
        end

        function deletingTheCameraFinishesTheFile(tc)
            cam = tc.recordingCamera;
            sim = phx.Simulation(tc.Ax, "RedrawMode", "full");
            tc.addTeardown(@() PhxTestCase.deleteIfValid(sim));
            sim.step(1, 100);
            delete(cam);
            tc.verifyFrames(30);
        end
    end

    methods (Access = private)
        function cam = recordingCamera(tc)
            tc.assumeTrue(any(strcmp({VideoWriter.getProfiles.Name}, "MPEG-4")), ...
                "VideoWriter cannot write MPEG-4 on this platform.");
            cam = phx.Camera(tc.Ball, tc.Ball, "PointA", [3 0 1], ...
                "RecordFile", tc.File, "RecordFPS", 30);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(cam));
        end

        function runFor(tc, duration)
            % A simulation of the scene, run for the duration in 10 ms
            % substeps and deleted
            sim = phx.Simulation(tc.Ax, "RedrawMode", "full");
            tc.addTeardown(@() PhxTestCase.deleteIfValid(sim));
            sim.step(duration, round(duration/0.01));
            delete(sim);
        end

        function verifyFrames(tc, count)
            % The file reads as a finished video of that many frames
            v = VideoReader(tc.File);
            tc.verifyEqual(v.NumFrames, count, "AbsTol", 1);
            tc.verifyEqual(v.Duration, count/30, "AbsTol", 1/30);
        end
    end
end
