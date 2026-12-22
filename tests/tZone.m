classdef tZone < PhxTestCase
%tZone Tests for phx.Zone spatial detection.
%
%   The detection-logic tests drive body positions by hand and call the
%   public update() method, so they need only graphics (a body owns an
%   hgtransform) and no physics engine. The pipeline tests build a real
%   phx.Simulation - watch-all enumeration, the static-anchor rule, passive
%   zones and seeding on rebuild - and therefore carry the "Engine" tag.
%
%   See also phx.Zone, phx.Measure

%   Copyright 2026 HUMUSOFT s.r.o.

    properties
        Ax
        EnterLog
        ExitLog
    end

    methods (TestMethodSetup)
        function setup(tc)
            tc.Ax = tc.prepareAxes;
            tc.EnterLog = phx.Body.empty;
            tc.ExitLog = phx.Body.empty;
        end
    end

    % --- Detection logic (engine-free, driven via update()) --------------
    methods (Test, TestTags = {'Graphics'})
        function emptyWatchIsCountZero(tc)
            % Watch-all with no simulation resolves to an empty watch set.
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            z = phx.Zone(anchor, "Size", [2 2 2]);
            z.update();
            tc.verifyEqual(z.Count, 0);
            tc.verifyEmpty(z.Contents);
        end

        function detectsEntryAndExitViaUpdate(tc)
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            target = tc.spawnBodyOn(tc.Ax, [5 0 0], "dynamic");   % starts outside
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", target, ...
                "EnteredFcn", @(zn, b) tc.onEnter(b), ...
                "ExitedFcn",  @(zn, b) tc.onExit(b));

            z.update();                               % still outside
            tc.verifyEqual(z.Count, 0);
            tc.verifyEmpty(tc.EnterLog);

            target.Position = [0 0 0];                % move inside
            z.update();
            tc.verifyEqual(z.Count, 1);
            tc.verifyEqual(z.EnteredCount, 1);
            tc.verifyEqual(z.Contents, target);
            tc.verifyNumElements(tc.EnterLog, 1);
            tc.verifyTrue(tc.EnterLog(1) == target);

            target.Position = [5 0 0];                % move back out
            z.update();
            tc.verifyEqual(z.Count, 0);
            tc.verifyEqual(z.ExitedCount, 1);
            tc.verifyNumElements(tc.ExitLog, 1);
        end

        function anchorExcludedFromWatchSet(tc)
            % The anchor is never its own content, even if explicitly listed.
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            b = tc.spawnBodyOn(tc.Ax, [0 0 0], "dynamic");
            z = phx.Zone(anchor, "Size", [4 4 4], "Bodies", [anchor b]);
            z.update();
            tc.verifyEqual(z.Count, 1);
            tc.verifyEqual(z.Contents, b);
        end

        function boxBoundaryRespectsSize(tc)
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            b = tc.spawnBodyOn(tc.Ax, [0 0 0], "dynamic");
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", b);   % box [-1,1]^3

            b.Position = [0.99 0 0]; z.update();
            tc.verifyEqual(z.Count, 1);
            b.Position = [1.01 0 0]; z.update();
            tc.verifyEqual(z.Count, 0);
        end

        function positionOffsetsTheZone(tc)
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            b = tc.spawnBodyOn(tc.Ax, [0 0 0], "dynamic");
            z = phx.Zone(anchor, "Position", [5 0 0], "Size", [2 2 2], "Bodies", b);

            b.Position = [5 0 0]; z.update();
            tc.verifyEqual(z.Count, 1);
            b.Position = [0 0 0]; z.update();
            tc.verifyEqual(z.Count, 0);
        end

        function zoneMovesWithTheAnchor(tc)
            % The zone frame is relative to the anchor, so moving the anchor
            % moves the zone; a fixed body drops out of it.
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "kinematic");
            b = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", b);

            z.update();
            tc.verifyEqual(z.Count, 1);               % b at the anchor origin
            anchor.Position = [10 0 0];               % zone travels away from b
            z.update();
            tc.verifyEqual(z.Count, 0);
        end

        function massAndCenterOfMassOfOccupants(tc)
            % Mass sums the occupants, CenterOfMass is their mass-weighted
            % mean; a body outside the zone contributes nothing.
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            a = tc.spawnBodyOn(tc.Ax, [0.5 0 0], "dynamic");
            b = tc.spawnBodyOn(tc.Ax, [-0.5 0.2 0], "dynamic");
            c = tc.spawnBodyOn(tc.Ax, [5 0 0], "dynamic");
            a.Mass = 1; b.Mass = 3; c.Mass = 5;
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", [a b c]);

            z.update();
            tc.verifyEqual(z.Mass, 4);
            tc.verifyEqual(z.CenterOfMass, [-0.25 0.15 0], "AbsTol", 1e-12);

            b.Position = [5 0 0];                     % b leaves, a remains
            z.update();
            tc.verifyEqual(z.Mass, 1);
            tc.verifyEqual(z.CenterOfMass, [0.5 0 0], "AbsTol", 1e-12);
        end

        function nonDynamicOccupantsCarryNoMass(tc)
            % Static and kinematic occupants count in Count, but not in Mass
            % or CenterOfMass: without a dynamic occupant the mass is 0 and
            % the centre NaN.
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "kinematic");
            s = tc.spawnBodyOn(tc.Ax, [0.5 0 0], "static");
            k = tc.spawnBodyOn(tc.Ax, [0 0.5 0], "kinematic");
            d = tc.spawnBodyOn(tc.Ax, [-0.5 0 0], "dynamic");
            s.Mass = 7; k.Mass = 7; d.Mass = 2;
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", [s k d]);

            z.update();
            tc.verifyEqual(z.Count, 3);
            tc.verifyEqual(z.Mass, 2);
            tc.verifyEqual(z.CenterOfMass, [-0.5 0 0], "AbsTol", 1e-12);

            d.Position = [5 0 0];                     % only non-dynamic bodies left
            z.update();
            tc.verifyEqual(z.Count, 2);
            tc.verifyEqual(z.Mass, 0);
            tc.verifyEqual(z.CenterOfMass, NaN(1, 3));
        end

        function bodyCountsByItsCenterOfMass(tc)
            % A body is inside when its centre of mass is, wherever its
            % origin lies: turned or with its CenterOfMass moved, it leaves
            anchor = tc.spawnBodyOn(tc.Ax, [0 0 0], "static");
            b = tc.spawnBodyOn(tc.Ax, [0 0 2], "dynamic");  % origin above the zone
            b.CenterOfMass = [0 0 -1.5];              % centre of mass inside it
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", b);

            z.update();
            tc.verifyEqual(z.Count, 1);
            tc.verifyEqual(z.CenterOfMass, [0 0 0.5], "AbsTol", 1e-12);

            b.Orientation = [1 0 0; 0 -1 0; 0 0 -1];  % upside down: centre at z = 3.5
            z.update();
            tc.verifyEqual(z.Count, 0);

            b.Orientation = eye(3);
            b.CenterOfMass = [0 0 1];                 % centre at z = 3
            z.update();
            tc.verifyEqual(z.Count, 0);
        end
    end

    % --- Pipeline integration (needs the engine) -------------------------
    methods (Test, TestTags = {'Engine', 'Graphics'})
        function watchAllSkipsStaticUnderStaticAnchor(tc)
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            kin = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0 0 3], ...
                "Shape", {"Sphere", "Diameter", 1});
            stat = phx.Body(tc.Ax, "Type", "static", "Position", [2 0 3], ...
                "Shape", {"Sphere", "Diameter", 1});
            z = phx.Zone(floor, "Position", [0 0 3], "Size", [8 8 4]);
            sim = phx.Simulation([floor kin stat]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.01, 1, -1);
            tc.verifyEqual(z.Count, 1);               % static scenery skipped
            tc.verifyEqual(z.Contents, kin);
        end

        function watchAllKeepsStaticUnderMovingAnchor(tc)
            tc.requireEngine;
            mover = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0 0 3], ...
                "Shape", {"Box", "Size", [1 1 1]});
            stat = phx.Body(tc.Ax, "Type", "static", "Position", [1 0 3], ...
                "Shape", {"Sphere", "Diameter", 1});
            z = phx.Zone(mover, "Size", [8 8 8]);      % anchor moves -> keep static
            sim = phx.Simulation([mover stat]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.01, 1, -1);
            tc.verifyEqual(z.Count, 1);               % the static body stays detectable
            tc.verifyEqual(z.Contents, stat);
        end

        function passiveZoneTalliedByUpdate(tc)
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            movers = phx.Body.empty;
            for i = 1:3
                movers(i) = phx.Body(tc.Ax, "Type", "kinematic", ...
                    "Position", [i-2 0 3], "Shape", {"Sphere", "Diameter", 1}); %#ok<AGROW>
            end
            z = phx.Zone(floor, "Position", [0 0 3], "Size", [8 8 4], ...
                "SimulationOrder", "none");
            sim = phx.Simulation([floor movers]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.01, 1, -1);
            tc.verifyEqual(z.Count, 0);               % passive: not evaluated while stepping
            z.update();
            tc.verifyEqual(z.Count, 3);               % tallied on demand
        end

        function seedSuppressesSpuriousEnter(tc)
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            resident = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0 0 3], ...
                "Shape", {"Sphere", "Diameter", 1});
            z = phx.Zone(floor, "Position", [0 0 3], "Size", [8 8 4], ...
                "EnteredFcn", @(zn, b) tc.onEnter(b)); %#ok<NASGU>
            sim = phx.Simulation([floor resident]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.5, 50, -1);
            tc.verifyEmpty(tc.EnterLog);              % already inside at build -> no enter
            tc.verifyEqual(z.Count, 1);
        end

        function rebuildKeepsResidentsAndWatchesNewBodies(tc)
            % A body added to the running simulation rebuilds the pipelines:
            % the resident already inside is not announced again, and the
            % new body, watched from the rebuild on, is announced when it
            % falls in
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            resident = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0 0 3], ...
                "Shape", {"Sphere", "Diameter", 1});
            z = phx.Zone(floor, "Position", [0 0 3], "Size", [8 8 4], ...
                "EnteredFcn", @(zn, b) tc.onEnter(b));
            sim = phx.Simulation([floor resident]);
            tc.addTeardown(@() delete(sim));
            sim.step(0.1, 10, -1);

            faller = phx.Body(tc.Ax, "Position", [2 0 10], "Shape", {"Sphere", "Diameter", 0.5});
            sim.addObjects(faller);
            sim.step(0.1, 10, -1);
            tc.verifyEmpty(tc.EnterLog, "The rebuild announced the resident again.");
            tc.verifyEqual(z.Count, 1);

            sim.step(1.1, 110, -1);                   % falls 5 m into the zone in 1 s
            tc.verifyNumElements(tc.EnterLog, 1);
            tc.verifyTrue(tc.EnterLog(1) == faller, "The new body was not watched.");
            tc.verifyEqual(z.Count, 2);
        end

        function fallingBodyFiresEnterAndExit(tc)
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            faller = phx.Body(tc.Ax, "Position", [0 0 10], ...
                "Shape", {"Sphere", "Diameter", 0.5});
            z = phx.Zone(floor, "Position", [0 0 5], "Size", [4 4 2]); % z in [4,6]
            sim = phx.Simulation([floor faller]);
            tc.addTeardown(@() delete(sim));

            sim.step(3, 600, -1);                     % falls through and lands below
            tc.verifyEqual(z.EnteredCount, 1);
            tc.verifyEqual(z.ExitedCount, 1);
            tc.verifyEqual(z.Count, 0);
        end

        function centerOfMassFollowsSimulatedBodies(tc)
            % After stepping, CenterOfMass of a passive zone agrees with the
            % engine-reported positions of the settled occupants.
            tc.requireEngine;
            floor = phx.Body(tc.Ax, "Type", "static", "Position", [0 0 0], ...
                "Shape", {"Box", "Size", [10 10 1]});
            a = phx.Body(tc.Ax, "Position", [1 0 2], "Shape", {"Sphere", "Diameter", 0.5});
            b = phx.Body(tc.Ax, "Position", [-1 1 2], "Shape", {"Sphere", "Diameter", 0.5});
            a.Mass = 1; b.Mass = 3;
            z = phx.Zone(floor, "Position", [0 0 2], "Size", [8 8 4], ...
                "SimulationOrder", "none");
            sim = phx.Simulation([floor a b]);
            tc.addTeardown(@() delete(sim));

            sim.step(1, 200, -1);
            z.update();
            tc.verifyEqual(z.Mass, 4);
            tc.verifyEqual(z.CenterOfMass, (1*a.Position + 3*b.Position)/4, ...
                "AbsTol", 1e-9);
        end

        function activeZoneCountsByCenterOfMass(tc)
            % A stepped zone reads the poses from the engine: a body whose
            % origin lies outside counts while its centre of mass is inside,
            % next to a body with its centre at its origin, and leaves when
            % its CenterOfMass is moved during the run
            tc.requireEngine;
            anchor = phx.Body(tc.Ax, "Type", "static", "Collisions", false);
            off = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0 0 2], "Collisions", false);
            off.CenterOfMass = [0 0 -1.5];
            plain = phx.Body(tc.Ax, "Type", "kinematic", "Position", [0.5 0 0], "Collisions", false);
            z = phx.Zone(anchor, "Size", [2 2 2], "Bodies", [off plain]);
            sim = phx.Simulation([anchor off plain], "Gravity", [0 0 0]);
            tc.addTeardown(@() delete(sim));

            sim.step(0.01, 1, -1);
            tc.verifyEqual(z.Count, 2);

            off.CenterOfMass = [0 0 1];               % centre at z = 3, outside
            sim.step(0.01, 1, -1);
            tc.verifyEqual(z.Count, 1);
            tc.verifyEqual(z.Contents, plain);
        end
    end

    methods (Access = private)
        function onEnter(tc, b)
            tc.EnterLog(end + 1) = b;
        end

        function onExit(tc, b)
            tc.ExitLog(end + 1) = b;
        end
    end

end
