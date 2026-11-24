function phxex_cantilever
% PHXEX_CANTILEVER Flexible cantilevers - balls dropped on an elastic and a plastic beam
%
% Two soft beams (phx.FlexibleBody of quadratic tetrahedra, E = 20 MPa)
% face each other, each set into its own wall at one end and carrying a
% plate at the other; both are welded into it with phx.IntersectionWeld.
% The left beam is elastic, the right one plastic: it yields at 500 kPa
% (YieldStress), hardening as it flows (HardeningModulus). The beams sag
% under their own weight and the plates, then a ball falls onto each
% plate: the elastic beam springs back to its sag, the plastic one keeps
% part of the bend. The beams are coloured by their von Mises stress, 0
% to 600 kPa.

%   Copyright 2026 HUMUSOFT s.r.o.

    figure(1);
    [viewer, ax] = phx.extra.Viewer("clear", "DefaultCameraTarget", [0 0 0.9], ...
        "DefaultCameraPosition", [0 -4.4 2.0]);

    phx.Body(ax, "Type", "static", "Position", [0 0 -0.1], ...
        "Shape", {"Box", "Size", [6 3 0.2], "Color", [0.7 0.7 0.7], "Texture", "tiles"});

    [elastic, tipE] = cantilever(ax, -1, Inf);
    [plastic, tipP] = cantilever(ax, 1, 5e5);

    sim = phx.Simulation(ax);
    sag = @(beam, tip) 1 - mean(beam.CurrentVertices(tip, 3));
    lowest = [0 0];
    while sim.Time < 4
        sim.step(0.02, 4);
        sags = [sag(elastic, tipE) sag(plastic, tipP)];
        lowest = max(lowest, sags);
        viewer.displayText(sprintf("t = %4.2f s   tip sag: elastic %3.0f mm, plastic %3.0f mm", ...
            sim.Time, 1e3*sags));
    end
    fprintf("The tips sagged by up to %.0f mm (elastic) and %.0f mm (plastic), and ended at %.0f and %.0f mm.\n", ...
        1e3*lowest, 1e3*sags);
    delete(sim);

end

function [beam, tip] = cantilever(ax, side, yieldStress)
% A beam set into a wall on the given side (-1 left, 1 right), 1 m out of
% it towards the middle with its root 6 cm deep in it, a plate at its free
% end and a ball above the plate; returns the beam and its vertices at the
% free end
    L = 1; embed = 0.06; gap = 0.5;
    face = side*(gap/2 + L);   % the face of the wall
    in = -side;                % the direction out of the wall

    wall = phx.Body(ax, "Type", "static", "Position", [face - in*0.15 0 0.7], ...
        "Shape", {"Box", "Size", [0.3 0.8 1.4], "Color", [0.55 0.5 0.45]});
    beam = phx.FlexibleBody(ax, "Shape", {"Box", "Size", [L + embed, 0.12, 0.1], "ElementResolution", 2}, ...
        "Position", [face + in*(L - embed)/2 0 1], ...
        "Density", 1100, "YoungsModulus", 20e6, "PoissonsRatio", 0.45, "LinearDamping", 3, ...
        "YieldStress", yieldStress, "HardeningModulus", 2e6, "Colormap", turbo(64), "ColorRange", [0 6e5]);
    plate = phx.Body(ax, "Position", [face + in*(L - 0.12) 0 1.05], ...
        "Shape", {"Box", "Size", [0.24 0.3 0.04], "Color", [0.85 0.65 0.2]}, ...
        "Mass", 2, "Inertia", 2*[0.0916 0.0592 0.1476]/12);
    phx.IntersectionWeld(beam, wall);
    phx.IntersectionWeld(beam, plate);

    phx.Body(ax, "Position", [face + in*(L - 0.12) 0 2.4], "Shape", {"Sphere", "Radius", 0.1}, ...
        "Mass", 4, "Inertia", 0.4*4*0.07^2*[1 1 1]);

    tip = abs(beam.Vertices(:, 1) - in*(L + embed)/2) < 1e-9;
end
