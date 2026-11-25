function phxex_ringpress(rings)
% PHXEX_RINGPRESS Ring press - plastic rings crushed, turned rigid and pushed into a bin
%
% A ring (a short phx.shape.Tube filling a phx.FlexibleBody) of an
% elastic-plastic material, E = 50 MPa and YieldStress 1 MPa with some
% hardening, lies across the lower die of a press. The ram - a kinematic
% piston rod driven by its LinearVelocity, with the upper die, a 100 kg
% body, held on it by a phx.FixedJoint - comes down slowly, crushes the
% ring to half its outer diameter and goes back up: unloaded, the ring
% springs back only by its elastic part. The force of the press, the
% weight of the die less the force of that joint on it, is plotted
% against the crush in the lower left corner. The formed ring then
% becomes a rigid body (copyAsRigidBody, in a plain colour instead of the
% colours of its von Mises stress, 0 to 1.5 MPa), and a pusher behind it
% sweeps it off the die into a bin in front of the press. A new ring
% follows, its wall thinner or thicker than the last.
%
% phxex_ringpress(rings) presses the given number of rings, 3 by default.

%   Copyright 2026 HUMUSOFT s.r.o.

    arguments
        rings (1, 1) double {mustBeInteger, mustBePositive} = 3
    end

    figure(1);
    [viewer, ax] = phx.extra.Viewer("clear", "DefaultCameraTarget", [0 0 0.5], ...
        "DefaultCameraPosition", [0 -1.9 0.8], "Texture", "tiles");

    % The press: a base with the lower die, two columns and a crosshead
    frame = [0.25 0.3 0.4]; steel = [0.6 0.62 0.65];
    phx.Body(ax, "Type", "static", "Position", [0 0 -0.1], ...
        "Shape", {"Box", "Size", [6 3 0.2], "Color", [0.7 0.7 0.7], "Texture", "tiles"});
    phx.Body(ax, "Type", "static", "Position", [0 0 0.225], "Shape", {"Box", "Size", [1.2 0.6 0.45], "Color", frame});
    phx.Body(ax, "Type", "static", "Position", [0 0 0.475], "Shape", {"Box", "Size", [0.6 0.6 0.05], "Color", steel/2, "Texture", "stone", "TextureBlend", 0.25});
    for x = [-0.5 0.5]
        phx.Body(ax, "Type", "static", "Position", [x 0 1.05], ...
            "Shape", {"Cylinder", "Diameter", 0.08, "Height", 1.2, "Color", steel, "Texture", "scratches", "TextureBlend", 0.5});
    end
    phx.Body(ax, "Type", "static", "Position", [0 0 1.75], "Shape", {"Box", "Size", [1.2 0.6 0.2], "Color", frame});

    % The bin in front of the press
    phx.assembly.arena(ax, "Size", [0.84 0.6 0.25], "Thickness", 0.03, "Position", [0 -0.65 0.03], ...
        "Color", [0.6 0.45 0.3]);

    % The ram: the upper die, 3 cm above a ring, fixed to the piston rod; a
    % heavy die keeps still against the ring within a step, a light one
    % would make the steps slow and the force noisy. The pusher sits behind
    % the die on its own rod.
    die = 0.5; outer = 0.3; top = die + outer + 0.03; dieMass = 100;
    upper = phx.Body(ax, "Position", [0 0 top + 0.025], ...
        "Shape", {"Box", "Size", [0.6 0.4 0.05], "Color", steel/2, "Texture", "stone", "TextureBlend", 0.25}, "Mass", dieMass);
    rod = phx.Body(ax, "Type", "kinematic", "Position", [0 0 top + 0.6], ...
        "Shape", {"Cylinder", "Diameter", 0.12, "Height", 1.1, "Color", steel, "Texture", "scratches", "TextureBlend", 0.5});
    holder = phx.FixedJoint(rod, upper, "TransformB", upper.Transform\rod.Transform, "Visible", false);
    back = 0.33;
    pusher = [phx.Body(ax, "Type", "kinematic", "Position", [0 back die + 0.07], ...
            "Shape", {"Box", "Size", [0.3 0.04 0.12], "Color", steel}), ...
        phx.Body(ax, "Type", "kinematic", "Position", [0 back + 0.32 die + 0.07], ...
            "Shape", {"Cylinder", "Diameter", 0.06, "Height", 0.6, "Axis", "y", "Color", steel})];

    % The press force against the crush, ring by ring, in the lower left
    % corner above the status line (pixels, which keep it in the corner)
    inset = uiaxes(viewer.Figure, "Position", [10 50 300 300], ...
        "XLim", [0 160], "YLim", [0 4], "Box", "on");
    grid(inset, "on");
    xlabel(inset, "crush (mm)");
    ylabel(inset, "force (kN)");
    inset.Toolbar.Visible = "off";
    disableDefaultInteractivity(inset);
    curve = line(inset, NaN, NaN, "LineWidth", 1.5);

    % Decimetre parts: a LengthScale of 0.1 m keeps the contact margins of
    % the rigid rings in the bin small
    sim = phx.Simulation(ax, "EngineSettings", phx.engine.Settings("LengthScale", 0.1), "PacingRate", 1);
    gap = @() upper.Position(3) - 0.025 - die;
    force = @() -dieMass*sim.Gravity(3) - holder.ForceB(3);
    extent = @(X) max(X) - min(X);
    walls = [0.03 0.024 0.036];   % the wall thickness of the rings in turn
    for k = 1:rings
        % A new ring on the die, coloured by its stress
        wall = walls(mod(k - 1, numel(walls)) + 1);
        ring = phx.FlexibleBody(ax, "Shape", {"Tube", "InnerDiameter", outer - 2*wall, "WallThickness", wall, ...
            "Height", 0.12, "Axis", "y", "ElementResolution", [1 36 3]}, "Position", [0 0 die + outer/2 + 0.002], ...
            "Density", 7800, "YoungsModulus", 50e6, "PoissonsRatio", 0.3, "YieldStress", 1e6, ...
            "HardeningModulus", 5e6, "LinearDamping", 2, "Colormap", turbo(64), "ColorRange", [0 1.5e6]);
        sim.addObjects(ring);
        shape = @() extent(ring.CurrentVertices(:, [1 3]));
        show = @(what) viewer.displayText(sprintf("ring %d of %d: %s   gap %3.0f mm   force %4.0f N   ring %3.0f x %3.0f mm", ...
            k, rings, what, 1e3*gap(), force(), 1e3*shape()));
        plotted = @(what) addPoint(curve, 1e3*(outer - gap()), force()/1e3, @() show(what));
        set(curve, "XData", NaN, "YData", NaN);
        title(inset, sprintf("ring %d, wall %.0f mm", k, 1e3*wall));

        % Settle, crush to half the diameter, lift
        runFor(sim, 0.5, @() false, @() show("settling"));
        rod.LinearVelocity = [0 0 -0.05];
        runFor(sim, Inf, @() gap() <= outer/2, @() plotted("pressing"));
        rod.LinearVelocity = [0 0 0.05];
        runFor(sim, Inf, @() gap() >= top - die, @() plotted("releasing"));
        rod.LinearVelocity = [0 0 0];
        runFor(sim, 0.5, @() false, @() show("released"));
        formed = shape();

        % The formed ring becomes a rigid body, swept into the bin
        part = ring.copyAsRigidBody("Envelope", "convex");
        delete(ring);
        status = sprintf("ring %d of %d: rigid, %3.0f x %3.0f mm, into the bin", k, rings, 1e3*formed);
        set(pusher, "LinearVelocity", [0 -1.0 0]);
        runFor(sim, Inf, @() pusher(1).Position(2) <= -0.42, @() viewer.displayText(status));
        set(pusher, "LinearVelocity", [0 1.0 0]);
        runFor(sim, Inf, @() pusher(1).Position(2) >= back, @() viewer.displayText(status));
        set(pusher, "LinearVelocity", [0 0 0]);
        runFor(sim, 0.5, @() false, @() viewer.displayText(status));
        fprintf("Ring %d, wall %.0f mm: crushed to %.0f mm, formed %.0f x %.0f mm, ended at y = %.2f m, z = %.2f m.\n", ...
            k, 1e3*wall, 1e3*outer/2, 1e3*formed, part.Position(2), part.Position(3));
    end
    delete(sim);

end

function addPoint(curve, x, y, show)
% Appends a point to the force curve and shows the status line
    set(curve, "XData", [curve.XData x], "YData", [curve.YData y]);
    show();
end

function runFor(sim, duration, done, show)
% Steps the simulation for the given time or until done() holds, calling
% show() after every step
    stop = sim.Time + duration;
    while sim.Time < stop - 1e-9 && ~done()
        sim.step(0.02, 4);
        show();
    end
end
