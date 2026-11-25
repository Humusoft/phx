function phxex_gravity(simTime, particleCount, showGraphs)
% PHXEX_GRAVITY Simulates particles orbiting a central star under mutual gravity
%
% Input Arguments:
%     simTime - total simulation time in seconds (default is 1000)
%     particleCount - total count of particles (default is 128)
%     showGraphs - plot the velocity of the central star (default is true)

%   Copyright 2026 HUMUSOFT s.r.o.

    arguments
        simTime (1, 1) double = 1000
        particleCount (1, 1) double = 128
        showGraphs (1, 1) logical = true
    end

    % Set parameters for the simulation
    particleDensity = 1e8;
    particleSize = 1;
    rng(7); % seed of the initial configuration

    % Clear the current figure and set up the viewer
    figure(1);
    [~, ax] = phx.extra.Viewer("clear", "ViewMode", "plain", "DefaultCameraPosition", [0 -100 0], "ViewMode", "plain");

    % Create a particle shape for the simulation
    particleShape = phx.shape.Sphere("Diameter", particleSize, "Segments", 5);

    % Initialize particles at random positions in a ring, moving tangentially
    for i = 1:particleCount
        theta = rand*2*pi;
        r = 15 + rand*10;
        d = (rand - 0.5)*5;
        particleShape = particleShape.nextColor;
        planets(i) = phx.Body(ax, "Position", [cos(theta)*r d sin(theta)*r], ...
                               "LinearVelocity", [-sin(theta) 0 cos(theta)]*sqrt(r)*1e-1, ...
                               "Shape", particleShape, "Density", particleDensity);
    end

    % Create a central body (star) for the simulation
    centralShape = phx.shape.Sphere("Diameter", 1, "Segments", 20, "Color", [1 1 1]);
    planets(end+1) = phx.Body(ax, "Position", [0 0 0], "Shape", centralShape, "Density", 1e11);

    % Set up logging for the central body's linear velocity
    log1 = phx.Logger(planets(end), "Parameters", "LinearVelocity", "Frequency", 10);
    phx.Trace(planets(end), "Color", centralShape.Color, "TracePoints", 1000);

    % Add gravity interaction to all bodies
    phx.Monopole(planets, "Attractivity", 6.67430e-11, "Charge", [planets.Mass], "Visible", false);

    % Create and run the simulation
    sim = phx.Simulation(planets, "Gravity", 0, "FrameSpacing", 1);
    sim.step(simTime, simTime*10); % Step through the simulation
    delete(sim);

    % View logged data
    if showGraphs
        figure(2);
        plot(log1.Time, log1.Data); % Plot the velocity of the central star
        title("Central star velocity");
    end

end