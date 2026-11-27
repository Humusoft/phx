function phxex_satellite(Viscosity)
% PHXEX_SATELLITE Spinning satellite in zero gravity turned to a flat spin by the liquid in its tank
%
% Two identical satellites spin about their long axis, the axis of the
% smallest moment of inertia, with a slight wobble. Each is a capsule
% tank with an engine nozzle, a dish antenna on a mast and four whip
% antennas (see buildSatellite below). The tank of the left one is
% empty, the right one carries a ring of viscous liquid along its wall. A
% rigid body keeps such a spin for ever: its angular momentum and its
% energy are both conserved. The liquid inside the right tank lags behind
% the wobbling wall and turns kinetic energy into heat, while the angular
% momentum stays; the least energy for a given angular momentum is a spin
% about the axis of the largest moment of inertia, so the wobble grows
% until the satellite tumbles end over end. Explorer 1, the first US
% satellite, did just that in 1958, its flexible whip antennas taking the
% energy. Traces of the dish tips show the wobble cones; the plots after
% the run show the nutation angles and the energy and angular momentum of
% the filled satellite.
%
% Input Arguments:
%     Viscosity - dynamic viscosity of the liquid (Pa s)
%
% Example:
%     phxex_satellite         % default viscosity
%     phxex_satellite(2)      % a thicker liquid, locked closer to the wall
%     phxex_satellite(0)      % no viscosity, the liquid slides along the wall
%
% See also phx.Liquid, phx.FixedJoint, phx.Trace, phxex_gyrostab

%   Copyright 2026 HUMUSOFT s.r.o.

    arguments
        Viscosity (1, 1) double {mustBeNonnegative} = 0.5
    end

    % Figure setup
    figure(1);
    [viewer, ax] = phx.extra.Viewer("clear", "Texture", "nebula", ...
        "DefaultCameraPosition", [0 -5.5 1.5], "DefaultCameraTarget", [0 0 0]);

    % Tank geometry and spin
    D = 0.5;                    % outer diameter (m)
    H = 0.8;                    % length of the cylindrical part (m)
    wall = 0.02;                % wall thickness (m)
    spin = [0.2 0 2*pi];        % initial angular velocity: 1 rev/s plus a wobble (rad/s)
    d = 0.02;                   % particle spacing of the liquid (m)

    % Two equal satellites side by side
    sats = {buildSatellite(ax, [-1.1 0 0], D, H, wall, spin), ...
            buildSatellite(ax, [1.1 0 0], D, H, wall, spin)};
    tanks = [sats{1}(1) sats{2}(1)];

    % A ring of liquid along the cylindrical wall of the right tank, about
    % 30 % of the cavity cross-section, spinning with the tank; it ends a
    % quarter of the spacing short of the wall, so that the wall does not
    % push the outermost particles in with a jolt
    rc = D/2 - wall;            % cavity radius
    rIn = sqrt(0.7)*rc;
    rOut = rc - d/4;
    liquid = phx.Liquid(ax, "Position", tanks(2).Position, "Spacing", d, "SoundSpeed", 20, ...
        "Viscosity", Viscosity, "Color", [0.2 0.5 1], ...
        "Shape", {"Tube", "InnerDiameter", 2*rIn, "WallThickness", rOut - rIn, "Height", H});
    liquid.Velocities = cross(repmat(spin, liquid.Count, 1), liquid.Vertices, 2);

    % Simulation in zero gravity; contact tolerances of the order of the
    % particle spacing
    sim = phx.Simulation(ax, "Gravity", [0 0 0], ...
        "EngineSettings", phx.engine.Settings("LengthScale", d, "Threads", 8));

    % The angular momentum of each satellite (with its liquid) keeps its
    % direction
    L1 = momentum(sats{1}, []);
    [L0, E0] = momentum(sats{2}, liquid);
    axisL = [L1; L0]./vecnorm([L1; L0], 2, 2);

    % Run, 0.5 ms steps, recording the nutation angles (between the tank
    % axis and its angular momentum) and the energy and angular momentum of
    % the filled satellite
    dt = 0.02;
    n = 600;
    t = (1:n)'*dt;
    nutation = zeros(n, 2);
    LE = zeros(n, 2);
    for k = 1:n
        sim.step(dt, 40, 40);
        for i = 1:2
            nutation(k, i) = acosd(abs(tanks(i).Orientation(:, 3)'*axisL(i, :)'));
        end
        [L, E] = momentum(sats{2}, liquid);
        LE(k, :) = [norm(L)/norm(L0) E/E0];
        viewer.displayText(sprintf("t = %4.1f s   |   nutation: empty %4.1f deg, filled %4.1f deg", ...
            sim.Time, nutation(k, :)));
    end
    delete(sim);

    % Plot the nutation angles, the energy and the angular momentum
    clf(figure(2));
    tiles = tiledlayout(2, 1);
    nexttile;
    plot(t, nutation, "LineWidth", 1.3);
    grid on; ylabel("nutation [deg]"); ylim([0 90]);
    legend("empty", "filled", "Location", "east");
    title(sprintf("Spinning satellite with a liquid of %g Pa s", Viscosity));
    nexttile;
    plot(t, LE, "LineWidth", 1.3);
    grid on; xlabel("time [s]"); ylabel("filled satellite / initial");
    legend("angular momentum", "kinetic energy", "Location", "southwest");
    linkaxes(findobj(tiles, "Type", "axes"), "x");

end

% ---------------------------------------------------------------------------
function bodies = buildSatellite(ax, pos, D, H, wall, spin)
% A satellite around a see-through capsule tank (the first of the returned
% bodies) along z: an engine nozzle at the bottom, a dish antenna on a mast
% at the top and four whip antennas around the middle, each a light body
% welded to the tank and kept out of the collisions. All start in the
% rigid spin of the tank.

    tank = phx.Body(ax, "Position", pos, "Shape", {"CapsuleShell", "Diameter", D, "Height", H, ...
        "WallThickness", wall, "Axis", "z", "Color", [0.8 0.82 0.85], "Material", "metal", ...
        "Texture", "checker", "TextureBlend", 0.3, "Alpha", 0.35});
    tank.Mass = 50;
    zEnd = (H + D)/2;                           % tip of the tank

    % Dish: a paraboloid shell of 0.2 m radius, opening upwards
    rd = linspace(0, 0.2, 11)';
    zd = rd.^2/0.6;
    dish = [zd rd; flipud(zd + 0.01) flipud(rd)];

    % Parts: offset from the tank centre, shape, mass
    dark = [0.25 0.25 0.28];
    parts = {
        [0 0 -zEnd - 0.08], {"Cone", "Diameter", [0.28 0.1], "Height", 0.2, "Color", dark, "Material", "metal"}, 3
        [0 0 zEnd + 0.1],   {"Cylinder", "Diameter", 0.04, "Height", 0.25, "Color", dark}, 0.5
        [0 0 zEnd + 0.22],  {"Revolution", "Profile", dish, "Envelope", "concave", "Color", [0.95 0.95 0.92]}, 1
        };
    whips = {[1 0 0], "x"; [0 1 0], "y"; [-1 0 0], "x"; [0 -1 0], "y"};
    for i = 1:4
        parts(end+1, :) = {(D/2 + 0.25)*whips{i, 1}, {"Cylinder", "Diameter", 0.012, "Height", 0.5, ...
            "Axis", whips{i, 2}, "Color", [0.85 0.7 0.3], "Material", "metal"}, 0.2};   %#ok<AGROW>
    end

    tank.AngularVelocity = spin;
    bodies = tank;
    for i = 1:size(parts, 1)
        p = parts{i, 1};
        part = phx.Body(ax, "Position", pos + p, "Collisions", false, "Shape", parts{i, 2});
        part.Mass = parts{i, 3};
        part.AngularVelocity = spin;
        part.LinearVelocity = cross(spin, p);
        phx.FixedJoint(tank, part, "PointA", p, "Visible", false);
        bodies(end+1) = part;   %#ok<AGROW>
    end
    phx.Trace(bodies(4), "Point", [0 0 0.08], "TracePoints", 600, "Color", [1 0.7 0.3]);
end

function [L, E] = momentum(bodies, liquid)
% Angular momentum and kinetic energy of the bodies and the liquid about
% their common centre of mass

    M = [bodies.Mass]';
    X = vertcat(bodies.Position);
    V = vertcat(bodies.LinearVelocity);
    if ~isempty(liquid)
        n = liquid.Count;
        M = [M; repmat(liquid.ParticleMass, n, 1)];
        X = [X; liquid.CurrentVertices];
        V = [V; liquid.CurrentVelocities];
    end
    c = sum(M.*X, 1)/sum(M);
    vc = sum(M.*V, 1)/sum(M);
    L = sum(M.*cross(X - c, V - vc, 2), 1);
    E = 0.5*sum(M.*(V - vc).^2, "all");
    for b = bodies
        R = b.Orientation;
        I = R*diag(b.Inertia)*R';
        w = b.AngularVelocity(:);
        L = L + (I*w)';
        E = E + 0.5*w'*I*w;
    end
end
