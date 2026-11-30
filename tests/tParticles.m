classdef tParticles < PhxTestCase
%tParticles Tests for phx.Particles.
%
%   The bookkeeping tests add, remove and set particles before a simulation
%   exists, fill a Shape with touching particles and check the documented
%   errors; they need neither graphics nor the engine. The simulation tests ("Engine" tag) check that a running
%   group reads and writes its particles through the engine, that a force
%   changes the velocity of its particle by F*dt/m, that particles come to
%   rest on a floor, and that the state survives the end of the simulation.
%   The drawing tests ("Graphics" tag) draw the group in each Style, in
%   plain axes and in axes of the Viewer: one drawing shown at a time,
%   spheres of the Radius at the particles in their shades of RandomTint,
%   a surface around them, and spheres that follow a running group.
%
%   See also phx.Particles

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant, Access = private)
        R = 0.05     % particle radius
        Dt = 0.005
    end

    properties (TestParameter)
        Viewer = struct("PlainAxes", false, "ViewerAxes", true)
    end

    % --- Bookkeeping (no engine) ------------------------------------------
    methods (Test)
        function groupReportsItsParticles(tc)
            P = [0 0 1; 1 0 1; 0 1 2];
            p = phx.Particles([], "Vertices", P, "Radius", tc.R, "Density", 2000);
            tc.verifyEqual(p.Count, 3);
            tc.verifyEqual(p.CurrentVertices, P);
            tc.verifyEqual(p.Velocities, zeros(3));
            tc.verifyEqual(p.ParticleMass, 2000*4/3*pi*tc.R^3, "RelTol", 1e-12);
            tc.verifyEqual(p.Mass, 3*p.ParticleMass, "RelTol", 1e-12);
            tc.verifyEqual(p.boundingBox, [min(P) - tc.R; max(P) + tc.R], "AbsTol", 1e-12);
        end

        function massesSetTheDensity(tc)
            % Mass and ParticleMass are views of Density; given to the
            % constructor before Vertices and Radius they still count them
            p = phx.Particles([], "Mass", 6, "Vertices", [0 0 1; 1 0 1; 2 0 1], "Radius", tc.R);
            tc.verifyEqual(p.Mass, 6, "RelTol", 1e-12);
            tc.verifyEqual(p.Density, 2/(4/3*pi*tc.R^3), "RelTol", 1e-12);
            p.ParticleMass = 0.5;
            tc.verifyEqual(p.Mass, 1.5, "RelTol", 1e-12);
            p.add([3 0 1]);
            tc.verifyEqual(p.Mass, 2, "RelTol", 1e-12, "Density stays as particles come.");
            tc.verifyError(@() set(phx.Particles([]), "Mass", 1), "phx:Particles:noParticles");
        end

        function emptyGroupHasNoBoundingBox(tc)
            p = phx.Particles([]);
            tc.verifyEqual(p.Count, 0);
            tc.verifyEqual(p.boundingBox, [Inf Inf Inf; -Inf -Inf -Inf]);
        end

        function addAndRemoveKeepTheOrder(tc)
            p = phx.Particles([], "Vertices", [0 0 1; 1 0 1]);
            p.add([2 0 1; 3 0 1], [0 0 1; 0 0 2]);
            tc.verifyEqual(p.CurrentVertices(:, 1)', 0:3);
            tc.verifyEqual(p.Velocities(:, 3)', [0 0 1 2]);
            p.remove(2);
            tc.verifyEqual(p.CurrentVertices(:, 1)', [0 2 3]);
            p.remove([true false true]);
            tc.verifyEqual(p.CurrentVertices, [2 0 1]);
        end

        function invalidInputsAreRejected(tc)
            p = phx.Particles([], "Vertices", [0 0 1; 1 0 1]);
            tc.verifyError(@() p.add([0 0 0], [0 0 0; 1 1 1]), "phx:Particles:sizeMismatch");
            tc.verifyError(@() p.remove(3), "phx:Particles:badIndex");
            tc.verifyError(@() p.remove([true false true]), "phx:Particles:sizeMismatch");
            tc.verifyError(@() set(p, "Velocities", zeros(3)), "phx:Particles:sizeMismatch");
            p.Velocities = [1 2 3];
            tc.verifyEqual(p.Velocities, [1 2 3; 1 2 3], "One row sets all particles alike.");
            tc.verifyError(@() p.applyForce([0 0 1]), "phx:Particles:notSimulated");
            tc.verifyError(@() phx.Particles([], "Vertices", zeros(phx.Particles.MaxCount + 1, 3)), ...
                "phx:Particles:tooMany");
        end

        function shapeFillsWithTouchingParticles(tc)
            % A Shape is filled on a lattice of the particles' diameter;
            % a Mass given with it counts the particles it filled
            p = phx.Particles([], "Mass", 2, "Shape", {"Sphere", "Diameter", 0.2}, "Radius", 0.01);
            P = p.CurrentVertices;
            tc.verifyCubicLattice(P, 0.02, "The particles touch.");
            tc.verifyLessThan(max(vecnorm(P, 2, 2)), 0.1, "They lie inside the sphere.");
            tc.verifyEqual(p.Count*0.02^3, 4/3*pi*0.1^3, "RelTol", 0.05);
            tc.verifyEqual(p.Mass, 2, "RelTol", 1e-12);
            p.Radius = 0.02;
            tc.verifyCubicLattice(p.CurrentVertices, 0.04, "A new Radius fills again.");
        end

        function shapeTakesOneRowOfVelocities(tc)
            % Velocities given with a Shape apply to the particles it fills,
            % whatever the order of the arguments
            p = phx.Particles([], "Velocities", [1 0 0], "Shape", {"Box", "Size", [0.2 0.2 0.2]}, "Radius", 0.05);
            tc.verifyEqual(p.Velocities, repmat([1 0 0], p.Count, 1));
            tc.verifyGreaterThan(p.Count, 0);
        end

        function shapeErrors(tc)
            tc.verifyError(@() phx.Particles([], "Shape", {"Box"}, "Vertices", [0 0 0]), "phx:Particles:shapeAndVertices");
            tc.verifyError(@() phx.Particles([], "Shape", {"Box", "Size", [1 1 1]}, "Radius", 0.01), ...
                "phx:Particles:tooMany");
        end

        function verticesAreInTheFrameOfTheGroup(tc)
            % Position and Orientation place the Vertices and turn the
            % Velocities; CurrentVertices and CurrentVelocities are in the
            % world frame; add takes world points
            R = phx.internal.Math.rot321([0 0 pi/2]);
            p = phx.Particles([], "Vertices", [1 0 0; 2 0 0], "Position", [0 0 1], "EulerAngles", [0 0 pi/2]);
            tc.verifyEqual(p.Vertices, [1 0 0; 2 0 0]);
            tc.verifyEqual(p.CurrentVertices, [1 0 0; 2 0 0]*R' + [0 0 1], "AbsTol", 1e-12);
            p.add([0 3 1]);
            tc.verifyEqual(p.Vertices(3, :), [3 0 0], "AbsTol", 1e-12, "A world point in the group frame.");
            bbox = p.boundingBox;
            tc.verifyEqual(bbox(2, :), [0 3 1] + p.Radius, "AbsTol", 1e-12);
            p.Velocities = [1 0 0; 0 1 0; 0 0 1];
            tc.verifyEqual(p.CurrentVelocities, p.Velocities*R', "AbsTol", 1e-12, ...
                "CurrentVelocities are the Velocities turned into the world.");
        end

        function positionsOfPHX2WarnAndAreWorldPoints(tc)
            % The Positions of PHX 2.0: world points, with a warning
            p = tc.verifyWarning(@() phx.Particles([], "Positions", [0 0 1; 1 0 1]), "phx:Particles:renamedProperty");
            tc.verifyEqual(p.Vertices, [0 0 1; 1 0 1]);
            p.Position = [0 0 2];
            P = tc.verifyWarning(@() p.Positions, "phx:Particles:renamedProperty");
            tc.verifyEqual(P, [0 0 3; 1 0 3]);
            tc.verifyWarning(@() set(p, "Positions", [0 0 2]), "phx:Particles:renamedProperty");
            tc.verifyEqual(p.Vertices, [0 0 0]);
        end

        function styleIsPointsByDefault(tc)
            p = phx.Particles([], "Vertices", [0 0 1]);
            tc.verifyEqual(p.Style, "points");
            p.Style = 'spheres';
            tc.verifyEqual(p.Style, "spheres", "Char is taken as a string.");
            tc.verifyError(@() set(p, "Style", "cubes"), "MATLAB:validators:mustBeMember");
        end
    end

    % --- Drawing (graphics) -------------------------------------------------
    methods (Test, TestTags = {'Graphics'})
        function eachStyleShowsOneDrawing(tc, Viewer)
            % Points at the particles, spheres of the Radius around them or
            % a surface over them (a block of touching particles: a lone
            % one shows only as a speck), one at a time
            [x, y, z] = ndgrid(2*tc.R*(0:2), 2*tc.R*(0:2), 0.1 + 2*tc.R*(0:1));
            P = [x(:) y(:) z(:)];
            p = phx.Particles(tc.drawingAxes(Viewer), "Vertices", P, "Radius", tc.R);
            for style = ["points" "spheres" "surface" "points"]
                p.Style = style;
                [h, V] = tc.drawn(p);
                tc.assertNumElements(h, 1, "One drawing shown for " + style + ".");
                switch style
                    case "points"
                        tc.verifyEqual(V, P, "AbsTol", 1e-6);
                    case "spheres"
                        tc.verifyEqual(tc.distanceToCenters(V, P), tc.R + 0*V(:, 1), "AbsTol", 1e-6, ...
                            "Every vertex on the sphere of its particle.");
                        tc.verifyEqual(size(V, 1), 18*42, "One sphere of 42 vertices per particle.");
                    case "surface"
                        tc.verifyNotEmpty(V);
                        tc.verifyLessThan(max(tc.distanceToCenters(V, P)), 2*tc.R, "The surface stays near the particles.");
                        tc.verifyLessThan(min(V), min(P), "It goes around them.");
                        tc.verifyGreaterThan(max(V), max(P), "It goes around them.");
                end
            end
        end

        function spheresTakeTheShadesOfTheParticles(tc, Viewer)
            % RandomTint shades each sphere, Color keeps the shades, add and
            % remove keep one sphere per particle, no tint draws one color
            color = [0.8 0.6 0.4];
            p = phx.Particles(tc.drawingAxes(Viewer), "Vertices", [0 0 0.1; 0.3 0 0.1; 0.6 0 0.1], ...
                "Radius", tc.R, "Color", color, "RandomTint", 0.5, "Style", "spheres");
            [~, V, C] = tc.drawn(p);
            tc.verifyEqual(size(C, 1), size(V, 1), "One color per vertex.");
            ratio = C./color;
            tc.verifyLessThanOrEqual(ratio, 1 + 1e-2);
            tc.verifyGreaterThanOrEqual(ratio, 0.5 - 1e-2);
            spread = @(x) max(x) - min(x);   % (range needs the Statistics Toolbox)
            tc.verifyLessThan(spread(ratio(:, 1) - ratio(:, 2)), 1e-2, "Shades of the one Color.");
            tc.verifyGreaterThan(spread(ratio(:, 1)), 1e-3, "The particles in different shades.");
            tc.verifyEqual(numel(unique(round(ratio(1:42, 1), 3))), 1, "One shade per sphere.");

            p.Color = [0.2 0.4 0.8];
            tc.verifyEqual(p.Color, [0.2 0.4 0.8], "AbsTol", 1/255);
            [~, ~, C2] = tc.drawn(p);
            tc.verifyEqual(C2(:, 3)./0.8, ratio(:, 1), "AbsTol", 1e-2, "A new Color keeps the shades.");

            p.add([0 0.3 0.1; 0.3 0.3 0.1]);
            p.remove(1);
            [~, V, C] = tc.drawn(p);
            tc.verifyEqual(size(V, 1), 4*42, "One sphere per particle after add and remove.");
            tc.verifyEqual(size(C, 1), size(V, 1));
            tc.verifyEqual(tc.distanceToCenters(V, p.CurrentVertices), tc.R + 0*V(:, 1), "AbsTol", 1e-6);

            p.RandomTint = 0;
            [~, ~, C] = tc.drawn(p);
            tc.verifyEqual(C, repmat([0.2 0.4 0.8], size(C, 1), 1), "AbsTol", 1/255, "No tint, one color.");
            tc.verifyEqual(p.Color, [0.2 0.4 0.8], "AbsTol", 1/255);
        end
    end

    % --- Simulation drawn (engine, graphics) --------------------------------
    methods (Test, TestTags = {'Engine', 'Graphics'})
        function spheresFollowTheRunningGroup(tc, Viewer)
            tc.requireEngine;
            p = phx.Particles(tc.drawingAxes(Viewer), "Vertices", [0 0 1; 0.3 0 1], "Radius", tc.R, "Style", "spheres");
            sim = tc.simulate({p}, [0 0 0]);
            p.Velocities = [1 0 0; 0 1 0];
            sim.step(0.1, 0.1/tc.Dt);
            [~, V] = tc.drawn(p);
            tc.verifyEqual(tc.distanceToCenters(V, p.CurrentVertices), tc.R + 0*V(:, 1), "AbsTol", 1e-5);
            tc.verifyEqual(p.CurrentVertices, [0.1 0 1; 0.3 0.1 1], "AbsTol", 1e-5);
        end
    end

    % --- Simulation (engine) ------------------------------------------------
    methods (Test, TestTags = {'Engine'})
        function runningGroupReadsAndWritesTheEngine(tc)
            tc.requireEngine;
            p = phx.Particles([], "Vertices", [0 0 1; 1 0 1], "Radius", tc.R);
            sim = tc.simulate({p}, [0 0 0]);
            p.Vertices = [0 0 2; 1 0 2];
            p.Velocities = [1 0 0; 0 0 0];
            sim.step(0.1, 0.1/tc.Dt, -1);
            tc.verifyEqual(p.CurrentVertices, [0.1 0 2; 1 0 2], "AbsTol", 1e-6);
            p.add([2 0 2]);
            tc.verifyEqual(p.Count, 3);
            p.remove(1);
            tc.verifyEqual(p.CurrentVertices(:, 1)', [1 2], "AbsTol", 1e-6);
        end

        function forceChangesTheVelocityOfItsParticle(tc)
            tc.requireEngine;
            p = phx.Particles([], "Vertices", [0 0 1; 1 0 1], "Radius", tc.R);
            sim = tc.simulate({p}, [0 0 0]);
            F = [0.5 0 0; 0 0 0];
            p.applyForce(F);
            sim.step(tc.Dt, 1, -1);
            tc.verifyEqual(p.Velocities, F*tc.Dt/p.ParticleMass, "AbsTol", 1e-6);
        end

        function particlesComeToRestOnTheFloor(tc)
            tc.requireEngine;
            floor = tc.spawnBody([0 0 -0.5], "Type", "static", "Shape", {"Box", "Size", [4 4 1]});
            [x, y] = meshgrid(-0.3:0.15:0.3);
            p = phx.Particles([], "Vertices", [x(:) y(:) 0.5 + 0*x(:)], "Radius", tc.R);
            sim = tc.simulate({floor, p});
            sim.step(1.5, 1.5/tc.Dt, -1);
            tc.verifyEqual(p.CurrentVertices(:, 3), tc.R + 0*x(:), "AbsTol", 0.1*tc.R);
            tc.verifyLessThan(max(vecnorm(p.Velocities, 2, 2)), 0.01);
        end

        function stateSurvivesTheSimulation(tc)
            tc.requireEngine;
            p = phx.Particles([], "Vertices", [0 0 1], "Radius", tc.R);
            sim = tc.simulate({p}, [0 0 0]);
            p.Velocities = [0 0 -1];
            sim.step(0.2, 0.2/tc.Dt, -1);
            delete(sim);
            tc.verifyEqual(p.CurrentVertices, [0 0 0.8], "AbsTol", 1e-6);
            tc.verifyEqual(p.Velocities, [0 0 -1], "AbsTol", 1e-6);
        end

        function turnedGroupKeepsItsFrameThroughTheRun(tc)
            % A group off the origin and turned: the engine takes the world
            % points, Vertices and Velocities read the group frame during
            % and after the run, CurrentVertices and CurrentVelocities the
            % world, and a new simulation goes on from where the last ended
            tc.requireEngine;
            R = phx.internal.Math.rot321([0 0 pi/2]);
            p = phx.Particles([], "Vertices", [1 0 0], "Position", [0 0 1], "EulerAngles", [0 0 pi/2], "Radius", tc.R);
            sim = tc.simulate({p}, [0 0 0]);
            tc.verifyEqual(p.CurrentVertices, [0 1 1], "AbsTol", 1e-6);
            p.Velocities = [1 0 0];
            tc.verifyEqual(p.CurrentVelocities, [0 1 0], "AbsTol", 1e-6, "Group x is world y.");
            sim.step(0.2, 0.2/tc.Dt, -1);
            tc.verifyEqual(p.Vertices, [1.2 0 0], "AbsTol", 1e-6, "Moving along group x.");
            tc.verifyEqual(p.Velocities, [1 0 0], "AbsTol", 1e-6);
            delete(sim);
            tc.verifyEqual(p.Vertices, [1.2 0 0], "AbsTol", 1e-6);
            tc.verifyEqual(p.Velocities, [1 0 0], "AbsTol", 1e-6);
            tc.verifyEqual(p.CurrentVertices, [1.2 0 0]*R' + [0 0 1], "AbsTol", 1e-6);
            tc.verifyEqual(p.CurrentVelocities, [0 1 0], "AbsTol", 1e-6);
            p.EulerAngles = [0 0 pi];
            tc.verifyEqual(p.CurrentVelocities, [-1 0 0], "AbsTol", 1e-12, "Turning the group turns its motion.");
            p.EulerAngles = [0 0 pi/2];
            sim = tc.simulate({p}, [0 0 0]);
            tc.verifyEqual(p.CurrentVertices, [0 1.2 1], "AbsTol", 1e-6);
            tc.verifyEqual(p.CurrentVelocities, [0 1 0], "AbsTol", 1e-6);
            p.add([0 0 3], [0 0 2]);
            tc.verifyEqual(p.Velocities(2, :), [0 0 2], "AbsTol", 1e-6, "Turned about z, z stays.");
            delete(sim);
            p.add([1 0 0], [1 0 0]);
            tc.verifyEqual(p.Velocities(3, :), [0 -1 0], "AbsTol", 1e-12, "add takes world velocities.");
        end
    end

    methods (Access = private)
        function sim = simulate(tc, objects, gravity)
            arguments
                tc
                objects
                gravity (1, 3) double = [0 0 -9.81]
            end
            sim = phx.Simulation(objects, "Gravity", gravity);
            tc.addTeardown(@() tc.deleteIfValid(sim));
        end

        function ax = drawingAxes(tc, viewer)
            % Plain axes, or axes the Viewer draws into (its world
            % primitives instead of patches)
            ax = tc.prepareAxes;
            if viewer
                setappdata(ax, "phxAxes", true);
            end
        end

        function [h, V, C] = drawn(tc, p)
            % The drawing shown, its vertices (Kx3, world) and their colors
            % (Kx3; one row when the drawing has one color)
            h = findobj(p.Graphics.Children, "flat", "Visible", "on");
            if ~isscalar(h)
                V = [];
                C = [];
                return
            end
            V = tc.verticesOf(h);
            if isa(h, "matlab.graphics.primitive.Patch")
                C = h.FaceVertexCData;
                if ~strcmp(h.FaceColor, "interp")
                    C = repmat(h.FaceColor, size(V, 1), 1);
                end
            elseif isa(h, "matlab.graphics.primitive.world.Marker")
                C = double(h.EdgeColorData(1:3, :)')/255;
            else
                C = double(h.ColorData(1:3, :)')/255;
                if h.ColorBinding == "object"
                    C = repmat(C, size(V, 1), 1);
                end
            end
        end
    end

    methods (Static, Access = private)
        function V = verticesOf(h)
            if isa(h, "matlab.graphics.primitive.Patch")
                V = h.Vertices;
            else
                V = double(h.VertexData');
            end
        end

        function d = distanceToCenters(V, P)
            % Distance of each vertex to the nearest particle centre
            d = min(sqrt(sum((permute(V, [1 3 2]) - permute(P, [3 1 2])).^2, 3)), [], 2);
        end
    end

end
