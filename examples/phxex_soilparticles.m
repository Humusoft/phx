function phxex_soilparticles
% PHXEX_SOILPARTICLES Excavator bucket scooping gravel made of particles
%
% phxex_soil with the heap of rocks replaced by gravel of phx.Particles: a
% cube of particles that falls into the walled bin.

%   Copyright 2026 HUMUSOFT s.r.o.

    % Resources directory of the examples
    resdir = fullfile(fileparts(mfilename("fullpath")), "res") + filesep;

    % Figure setup
    rng(0); % Set random seed for reproducibility
    [viewer, ax] = phx.extra.Viewer("clear", "DefaultCameraPosition", [-3, 6.6, 3], "DefaultCameraTarget", [0 0 0.6], "Texture", "Tiles");

    % Create static bodies representing the environment: a ground slab and a
    % bin of 1.5 x 3 m with walls 0.72 m high
    phx.Body(ax, "Type", "static", "Position", [0 0 0], "Shape", {"Box", "Size", [6 3 0.06], "Color", [1 1 1], "Texture", "cells", "TextureBlend", 0.5});
    phx.Body(ax, "Type", "static", "Position", [3.06 0 0.36], "Shape", {"Box", "Size", [0.06 3 0.72], "Color", [1 1 1]});
    phx.Body(ax, "Type", "static", "Position", [2.28 1.53 0.36], "Shape", {"Box", "Size", [1.5 0.06 0.72], "Color", [1 1 1]});
    phx.Body(ax, "Type", "static", "Position", [2.28 -1.53 0.36], "Shape", {"Box", "Size", [1.5 0.06 0.72], "Color", [1 1 1]});

    % Gravel of 67 mm stones: a 1 m cube filled with particles, turned by
    % 45 degrees about X, falls into the bin
    r = 0.0333;
    p = phx.Particles(ax, "Position", [2.2 0 1], "EulerAngles", [pi/4 0.15 0], "Shape", {"Box", "Size", [1 1 1]}, "Radius", r, "Density", 2600, ...
        "Color", [0.9 0.6 0.4], "RandomTint", 0.5, "MarkerSize", 18, "Sleeping", false, "Friction", 0.2);
    viewer.displayText("Particle count: "+p.Count);
    
    % Create a kinematic body (bucket of 1.2 m) for interaction
    exc = phx.Body(ax, "Type", "kinematic", "Position", [0 0 0.66], "Friction", 0.05, "Shape", {resdir+"Bucket.stl", "Scale", 0.012, "Centered", true, "Color", 0.4, "Envelope", "concave", "Style", "flat", "Texture", "stone", "TextureBlend", 0.2});

    % Motion automation
    time = [0; 2; 7; 10.6; 15.6; 17.6; 22.6];
    position = [0 0 0.66; 0 0 0.66; 2.1 0 0.66; 2.1 0 1.2; -0.9 0 1.2; -0.9 0 1.2; -0.9 0 1.2];
    angle = [0 0 0; 0 0 0; 0 0 0; 0 0 pi; 0 0 pi; 0 pi/2 pi; 0 0 pi];
    phx.Script(exc, {"Position", time, position, "pchip"}, {"EulerAngles", time, angle});

    % Simulation; contact tolerances for stones of 67 mm
    opt = phx.engine.Settings("Threads", 8, "LengthScale", 0.1, "ContactIterations", 10);
    sim = phx.Simulation(ax, "EngineSettings", opt, "FrameSpacing", 0.1); % Initialize the simulation
    sim.step(22.6, 2260); % Run the simulation
    delete(sim); % Clean up the simulation object

end
