classdef tCamera < PhxTestCase
%tCamera Tests for the video recording of phx.Camera.
%
%   A camera with a RecordFile writes one MPEG-4 file per simulation: the
%   file is finished when the simulation or the camera is deleted, and a
%   later simulation with the same camera writes it anew. The scenes
%   redraw on every substep (RedrawMode "full"), so the number of frames
%   follows from the simulated time and RecordFPS.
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
            tc.assumeTrue(any(strcmp({VideoWriter.getProfiles.Name}, "MPEG-4")), ...
                "VideoWriter cannot write MPEG-4 on this platform.");
            tc.Ax = tc.prepareAxes;
            tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            tc.Ball = tc.spawnBodyOn(tc.Ax, [0.6 -0.5 2]);
            tc.File = fullfile(tc.tempFolder, "camera.mp4");
        end
    end

    methods (Test, TestTags = {'Graphics', 'Engine'})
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
