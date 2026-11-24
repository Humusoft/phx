classdef tSoftBodies < PhxTestCase
%tSoftBodies Technical tests for phx.SoftBody, phx.FlexibleBody and phx.IntersectionWeld.
%
%   The physics of soft and flexible bodies is still being tuned, so these
%   tests check only their technical contract: the documented errors, the
%   rest shape and the quantities derived from the mesh before a simulation
%   exists, and, with the engine ("Engine" tag), that a simulation takes
%   the bodies in, moves them and welds a body into them.
%
%   See also phx.SoftBody, phx.FlexibleBody, phx.IntersectionWeld

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (Constant, Access = private)
        Half = 0.3   % half the edge of the test cube
    end

    % --- Configuration (no engine) ----------------------------------------
    methods (Test)
        function softBodyNeedsAMesh(tc)
            tc.verifyError(@() phx.SoftBody([]), "phx:SoftBody:noMesh");
        end

        function softBodyRestShapeIsPlaced(tc)
            [V, F] = tc.cube;
            R = [cos(0.5) -sin(0.5) 0; sin(0.5) cos(0.5) 0; 0 0 1];
            s = phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [1 2 3], "Orientation", R);
            tc.verifyEqual(s.CurrentVertices, V*R' + [1 2 3], "AbsTol", 1e-12);
            [lo, hi] = bounds(V*R' + [1 2 3], 1);
            tc.verifyEqual(s.boundingBox, [lo; hi], "AbsTol", 1e-12);
        end

        function flexibleBodyNeedsAMesh(tc)
            tc.verifyError(@() phx.FlexibleBody([]), "phx:FlexibleBody:noMesh");
            V = tc.cube;
            tc.verifyError(@() phx.FlexibleBody([], "Vertices", V, "Tetrahedra", ones(2, 5)), ...
                "phx:FlexibleBody:badTetrahedra");
        end

        function flexibleBodyDerivesSurfaceAndMass(tc)
            V = tc.cube;
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Density", 500);
            tc.verifySize(f.Faces, [48 3], "The surface of a cube is 12 triangles, each split into four.");
            tc.verifyEqual(f.Mass, 500*(2*tc.Half)^3, "RelTol", 1e-9);
            tc.verifyEqual(f.CurrentVertices(1:size(V, 1), :), V, "AbsTol", 1e-12);
        end

        function flexibleBodyMassSetsTheDensity(tc)
            % Mass given before the mesh is still taken after it
            V = tc.cube;
            f = phx.FlexibleBody([], "Mass", 2, "Vertices", V, "Tetrahedra", delaunay(V));
            tc.verifyEqual(f.Mass, 2, "RelTol", 1e-9);
            tc.verifyEqual(f.Density, 2/(2*tc.Half)^3, "RelTol", 1e-9);
            f.Vertices = 2*V;
            tc.verifyEqual(f.Mass, 16, "RelTol", 1e-9, "A new mesh keeps the Density.");
        end

        function velocitiesAreRowsOrOneForAll(tc)
            % Velocities are zero by default, one row sets all vertices
            % alike, a matrix of another number of rows fails, given before
            % the mesh as well; before a run CurrentVelocities read them,
            % on a Kx4 mesh with the vertices of the edges between their
            % ends
            [V, F] = tc.cube;
            s = phx.SoftBody([], "Vertices", V, "Faces", F);
            tc.verifyEqual(s.Velocities, zeros(8, 3));
            tc.verifyEqual(s.CurrentVelocities, zeros(8, 3));
            s.Velocities = [1 2 3];
            tc.verifyEqual(s.Velocities, repmat([1 2 3], 8, 1));
            tc.verifyEqual(s.CurrentVelocities, repmat([1 2 3], 8, 1));
            tc.verifyError(@() set(s, "Velocities", zeros(7, 3)), "phx:SoftBody:sizeMismatch");
            W = cross(repmat([0 0 2], 8, 1), V);
            s = phx.SoftBody([], "Velocities", W, "Vertices", V, "Faces", F);
            tc.verifyEqual(s.Velocities, W);

            T = delaunay(V);
            f = phx.FlexibleBody([], "Velocities", W, "Vertices", V, "Tetrahedra", T);
            tc.verifyEqual(f.Velocities, W);
            X = f.CurrentVertices;
            tc.verifyEqual(f.CurrentVelocities, cross(repmat([0 0 2], size(X, 1), 1), X), "AbsTol", 1e-12, ...
                "The vertices of the edges move as the turning body.");
            f.Velocities = [0 0 1];
            tc.verifyEqual(f.CurrentVelocities, repmat([0 0 1], size(X, 1), 1));
            tc.verifyError(@() set(f, "Velocities", zeros(7, 3)), "phx:FlexibleBody:sizeMismatch");
            f.Vertices = [V; 0 0 0];
            tc.verifyEqual(f.Velocities, repmat([0 0 1], 9, 1), "One row follows the mesh.");
            f.Vertices = V;
            f.Velocities = W;
            f.Vertices = [V; 0 0 0];
            tc.verifyError(@() f.CurrentVelocities, "phx:FlexibleBody:sizeMismatch", ...
                "Rows that no longer fit the mesh fail when they are used.");
        end

        function dampingOfPHX2WarnsAndIsLinearDamping(tc)
            % Damping, the name of PHX 2.0, warns and reads and writes
            % LinearDamping, also in the constructor
            [V, F] = tc.cube;
            make = {@(varargin) phx.SoftBody([], "Vertices", V, "Faces", F, varargin{:}), ...
                @(varargin) phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), varargin{:})};
            ids = ["phx:SoftBody:renamedProperty" "phx:FlexibleBody:renamedProperty"];
            for k = 1:2
                b = tc.verifyWarning(@() make{k}("Damping", 2), ids(k));
                tc.verifyEqual(b.LinearDamping, 2);
                tc.verifyEqual(tc.verifyWarning(@() b.Damping, ids(k)), 2);
                tc.verifyWarning(@() set(b, "Damping", 3), ids(k));
                tc.verifyEqual(b.LinearDamping, 3);
                tc.verifyWarningFree(@() make{k}("LinearDamping", 1));
            end
        end

        function velocitiesTurnWithTheRestShape(tc)
            % Velocities are in the body frame: a spin about the body's z
            % axis, cross(w, Vertices), is one about the turned axis in the
            % world, for every vertex including those of the edges
            [V, F] = tc.cube;
            R = phx.internal.Math.rot321([pi/2 0 0.3]);
            w = [0 0 2];
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V))};
            for k = 1:2
                b = bodies{k};
                set(b, "Position", [1 2 3], "Orientation", R, "Velocities", cross(repmat(w, 8, 1), V));
                X = b.CurrentVertices - [1 2 3];
                tc.verifyEqual(b.CurrentVelocities, cross(repmat(w*R', size(X, 1), 1), X), "AbsTol", 1e-12, class(b));
            end
        end

        function linearMeshGetsEdgeVertices(tc)
            V = tc.cube;
            T = delaunay(V);
            edges = unique(sort([T(:, [1 2]); T(:, [2 3]); T(:, [1 3]); T(:, [1 4]); T(:, [2 4]); T(:, [3 4])], 2), "rows");
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", T);
            tc.verifySize(f.CurrentVertices, [size(V, 1) + size(edges, 1) 3]);
            tc.verifyEqual(f.CurrentVertices(1:size(V, 1), :), V, "AbsTol", 1e-12, ...
                "The corner vertices come first.");
        end

        function meshSetsVerticesAndTetrahedra(tc)
            % A mesh in the form PDE Toolbox gives it: Nodes 3xN, Elements
            % 4xK or 10xK; an object whose Mesh is such a mesh works alike
            V = tc.cube;
            T = delaunay(V);
            f = phx.FlexibleBody([], "Mesh", struct("Nodes", V', "Elements", T'));
            tc.verifyEqual(f.Vertices, V);
            tc.verifyEqual(f.Tetrahedra, T);
            tc.verifyEqual(f.Mesh.Elements, T');
            g = phx.FlexibleBody([], "Mesh", struct("Mesh", struct("Nodes", V', "Elements", T')));
            tc.verifyEqual(g.Tetrahedra, T);
            tc.verifyError(@() phx.FlexibleBody([], "Mesh", struct("Nodes", V', "Elements", T(:, 1:3)')), ...
                "phx:FlexibleBody:badMesh", "A mesh of triangles is not a solid.");
            tc.verifyError(@() phx.FlexibleBody([], "Mesh", V), "phx:FlexibleBody:badMesh");
        end

        function meshTakesAPdeToolboxMesh(tc)
            tc.assumeTrue(exist("fegeometry", "file") > 0, "Needs PDE Toolbox.");
            gm = generateMesh(fegeometry(multicuboid(0.4, 0.2, 0.1)), Hmax=0.1);
            f = phx.FlexibleBody([], "Mesh", gm, "Density", 1000);
            tc.verifySize(f.Tetrahedra, [size(gm.Mesh.Elements, 2) 10], "A quadratic mesh by default.");
            tc.verifyEqual(f.Mass, 1000*0.4*0.2*0.1, "RelTol", 1e-9);
        end

        function shapeSetsTheMesh(tc)
            % A shape object and the cell shorthand give the mesh the shape
            % generates
            box = phx.shape.Box("Size", [0.4 0.2 0.1], "ElementResolution", 1);
            [V, T] = box.generateVolumetricMesh;
            f = phx.FlexibleBody([], "Shape", box, "Density", 1100);
            tc.verifyEqual(f.Vertices, V);
            tc.verifyEqual(f.Tetrahedra, T);
            tc.verifyEqual(f.Mass, 1100*0.4*0.2*0.1, "RelTol", 1e-9);
            g = phx.FlexibleBody([], "Shape", {"Box", "Size", [0.4 0.2 0.1], "ElementResolution", 1});
            tc.verifyEqual(g.Tetrahedra, T);
        end

        function shapeDensityOfPHX2WarnsAndIsTaken(tc)
            % A density given to the shape (PHX 2.0) warns; the body takes it
            % unless given its own Density or Mass, before or after the shape
            box = phx.shape.Box("Size", [0.4 0.2 0.1], "Density", 1100);
            f = tc.verifyWarning(@() phx.FlexibleBody([], "Shape", box), "phx:Shape:densityMoved");
            tc.verifyEqual(f.Density, 1100);
            f = tc.verifyWarning(@() phx.FlexibleBody([], "Density", 500, "Shape", box), "phx:Shape:densityMoved");
            tc.verifyEqual(f.Density, 500);
            f = tc.verifyWarning(@() phx.FlexibleBody([], "Shape", box, "Density", 500), "phx:Shape:densityMoved");
            tc.verifyEqual(f.Density, 500);
            f = tc.verifyWarning(@() phx.FlexibleBody([], "Mass", 2, "Shape", box), "phx:Shape:densityMoved");
            tc.verifyEqual(f.Mass, 2, "RelTol", 1e-9);
        end

        function flexibleBodyHasItsVolumeAndItsOwnDensity(tc)
            % The shape gives the mesh, the body the material: Volume of the
            % tetrahedra, Mass = Density*Volume, 1000 kg/m^3 by default;
            % Density and Mass together are refused
            shape = {"Box", "Size", [0.4 0.2 0.1], "ElementResolution", 1};
            f = phx.FlexibleBody([], "Shape", shape);
            tc.verifyEqual(f.Volume, 0.4*0.2*0.1, "RelTol", 1e-9);
            tc.verifyEqual(f.Density, 1000);
            f.Density = 800;
            tc.verifyEqual(f.Mass, 800*f.Volume, "RelTol", 1e-14);
            tc.verifyError(@() phx.FlexibleBody([], "Shape", shape, "Density", 800, "Mass", 2), ...
                "phx:FlexibleBody:densityAndMass");
        end

        function curvedMeshGivesTheMass(tc)
            % The tetrahedra count the volume of their curved edges
            sphere = phx.shape.Sphere("Diameter", 0.5);
            q = phx.FlexibleBody([], "Shape", sphere);
            tc.verifyEqual(q.Volume, sphere.computeVolume, "RelTol", 0.005);
        end

        function shapeMustGenerateAMesh(tc)
            V = tc.cube;
            tc.verifyError(@() phx.FlexibleBody([], "Shape", {"Box"}, "Vertices", V, "Tetrahedra", delaunay(V)), ...
                "phx:FlexibleBody:shapeAndMesh");
            tc.verifyError(@() phx.FlexibleBody([], "Shape", {"Box"}, "Mesh", struct("Nodes", V', "Elements", delaunay(V)')), ...
                "phx:FlexibleBody:shapeAndMesh");
            tc.verifyError(@() phx.FlexibleBody([], "Shape", {"Mesh", "Vertices", eye(4, 3), "Faces", [1 3 2; 1 2 4; 1 4 3; 2 3 4]}), "phx:Shape:noVolumetricMesh");
            tc.verifyError(@() phx.FlexibleBody([], "Shape", V), "phx:FlexibleBody:badShape");
        end

        function softBodyShapeSetsTheSurfaceNotTheMass(tc)
            % A shape object and the cell shorthand give the surface mesh the
            % shape generates; the mass stays that of the soft body
            box = phx.shape.Box("Size", [0.4 0.2 0.1], "ElementResolution", 1);
            [V, F] = box.generateSurfaceMesh;
            s = phx.SoftBody([], "Shape", box, "Mass", 3);
            tc.verifyEqual(s.Vertices, V);
            tc.verifyEqual(s.Faces, F);
            tc.verifyEqual(s.Mass, 3);
            g = tc.verifyWarning(@() phx.SoftBody([], "Shape", {"Box", "Size", [0.4 0.2 0.1], ...
                "Density", 1100, "ElementResolution", 1}), "phx:Shape:densityMoved");
            tc.verifyEqual(g.Faces, F);
            tc.verifyEqual(g.Mass, 1, "The default mass, not the density of the shape (PHX 2.0).");
        end

        function softBodyShapeMustGenerateAMesh(tc)
            [V, F] = tc.cube;
            tc.verifyError(@() phx.SoftBody([], "Shape", {"Box"}, "Vertices", V, "Faces", F), ...
                "phx:SoftBody:shapeAndMesh");
            tc.verifyError(@() phx.SoftBody([], "Shape", {"Mesh", "Vertices", eye(4, 3), "Faces", [1 3 2; 1 2 4; 1 4 3; 2 3 4]}), "phx:Shape:noSurfaceMesh");
            tc.verifyError(@() phx.SoftBody([], "Shape", V), "phx:SoftBody:badShape");
        end

        function flexibleBodyColormapKeepsColorAcrossSaveAndLoad(tc)
            % The colormap paints the surface while Color keeps its value;
            % both survive save and load, and an emptied colormap gives the
            % surface its Color back
            V = tc.cube;
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), ...
                "Color", [0 1 0], "Colormap", turbo(8));
            tc.verifyEqual(f.Color, [0 1 0]);

            file = fullfile(tc.tempFolder, "flexible.mat");
            save(file, "f");
            g = load(file).f;
            tc.verifyEqual(g.Colormap, turbo(8));
            tc.verifyEqual(g.Color, [0 1 0]);
            surface = findobj(g.Graphics, "Type", "patch");
            tc.verifyEqual(surface.FaceColor, 'interp');

            g.Colormap = [];
            tc.verifyEqual(surface.FaceColor, [0 1 0]);
        end

        function restOrientationHasTheViewsOfABody(tc)
            % EulerAngles, AxisAngle and Quaternion set and read the
            % Orientation of the rest shape, as they do on phx.Body
            [V, F] = tc.cube;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F, "EulerAngles", [0.1 0.2 0.3]), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "EulerAngles", [0.1 0.2 0.3])};
            for i = 1:2
                b = bodies{i};
                tc.verifyEqual(b.Orientation, phx.internal.Math.rot321([0.1 0.2 0.3]), "AbsTol", 1e-12);
                tc.verifyEqual(b.EulerAngles, [0.1 0.2 0.3], "AbsTol", 1e-12);
                b.AxisAngle = [0 0 1 pi/2];
                tc.verifyEqual(b.Orientation, [0 -1 0; 1 0 0; 0 0 1], "AbsTol", 1e-12);
                tc.verifyEqual(b.AxisAngle, [0 0 1 pi/2], "AbsTol", 1e-12);
                b.Quaternion = [cos(pi/8) sin(pi/8) 0 0];
                tc.verifyEqual(b.Orientation, phx.internal.Math.rotAA([1 0 0], pi/4), "AbsTol", 1e-12);
                tc.verifyEqual(b.Quaternion, [cos(pi/8) sin(pi/8) 0 0], "AbsTol", 1e-12);
                tc.verifyEqual(b.CurrentVertices(1:size(V, 1), :), V*b.Orientation', "AbsTol", 1e-12, ...
                    "The rest shape is turned.");
            end
        end

        function weldJoinsASoftBodyAndABody(tc)
            [V, F] = tc.cube;
            s = phx.SoftBody([], "Vertices", V, "Faces", F);
            b = tc.spawnBody([0 0 0]);
            tc.verifyError(@() phx.IntersectionWeld(b, b), "MATLAB:validators:mustBeA");
            w = phx.IntersectionWeld(s, b);
            tc.verifyEqual(w.VertexCount, 0, "Nothing is welded before the simulation starts.");
            delete(b);
            tc.verifyFalse(isvalid(w), "A weld without its body must go with it.");
        end

        function flexibleBodyIsElasticByDefault(tc)
            % YieldStress Inf keeps the material elastic; before a run the
            % plastic strain is zero at every vertex, the added ones too.
            % The yield stress must be positive, the hardening finite and
            % not negative.
            V = tc.cube;
            T = delaunay(V);
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", T);
            tc.verifyEqual(f.YieldStress, Inf);
            tc.verifyEqual(f.HardeningModulus, 0);
            tc.verifyEqual(f.PlasticStrain, zeros(size(f.CurrentVertices, 1), 1));
            tc.verifyError(@() phx.FlexibleBody([], "Vertices", V, "Tetrahedra", T, "YieldStress", 0), ...
                "MATLAB:validators:mustBePositive");
            tc.verifyError(@() phx.FlexibleBody([], "Vertices", V, "Tetrahedra", T, "HardeningModulus", -1), ...
                "MATLAB:validators:mustBeNonnegative");
            tc.verifyError(@() phx.FlexibleBody([], "Vertices", V, "Tetrahedra", T, "HardeningModulus", Inf), ...
                "MATLAB:validators:mustBeFinite");
        end
    end

    % --- Simulation (engine) ------------------------------------------------
    methods (Test, TestTags = {'Engine'})
        function softBodyFallsOntoTheFloor(tc)
            tc.requireEngine;
            [V, F] = tc.cube;
            s = phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [0 0 1], "Compliance", 1e-4);
            sim = tc.simulate({tc.floor, s});
            sim.step(1, 200, -1);
            Vnow = s.CurrentVertices;
            tc.verifySize(Vnow, size(V));
            tc.verifyLessThan(mean(Vnow(:, 3)), 0.9, "The soft body must fall.");
            tc.verifyGreaterThan(min(Vnow(:, 3)), -0.05, "The floor must stop it.");
        end

        function flexibleBodyFallsAndReportsStress(tc)
            tc.requireEngine;
            V = tc.cube;
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Position", [0 0 1]);
            sim = tc.simulate({tc.floor, f});
            sim.step(1, 200, -1);
            Vnow = f.CurrentVertices;
            tc.verifyLessThan(mean(Vnow(:, 3)), 0.9, "The flexible body must fall.");
            tc.verifyGreaterThan(min(Vnow(:, 3)), -0.05, "The floor must stop it.");
            tc.verifySize(f.VonMisesStress, [size(Vnow, 1) 1]);
            tc.verifyTrue(all(isfinite(f.VonMisesStress)));
        end

        function lastVerticesOutliveTheSimulation(tc)
            % After the run CurrentVertices read the last state, the rest
            % shape stays the Vertices; a change of the rest shape (here
            % its Position) brings the rest shape back, and a new run
            % starts from it
            tc.requireEngine;
            [V, F] = tc.cube;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [0 0 1], "Compliance", 1e-4), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Position", [0 0 1])};
            for k = 1:2
                b = bodies{k};
                rest = b.CurrentVertices;
                sim = tc.simulate({tc.floor, b});
                sim.step(0.5, 100, -1);
                last = b.CurrentVertices;
                delete(sim);
                tc.verifyEqual(b.CurrentVertices, last, class(b));
                tc.verifyLessThan(mean(last(:, 3)), mean(rest(:, 3)) - 0.05, class(b) + " fell.");
                tc.verifyEqual(b.Vertices, V, class(b) + " keeps its rest shape.");
                b.Position = [0 0 2];
                tc.verifyEqual(b.CurrentVertices, rest + [0 0 1], "AbsTol", 1e-12, class(b));
            end
        end

        function initialVelocitiesMoveTheBodies(tc)
            % Without gravity, Velocities given alike carry the bodies at
            % that velocity; CurrentVelocities read them from the engine
            % during the run and keep the last ones after it, until the rest
            % shape changes, while Velocities stay as given
            tc.requireEngine;
            [V, F] = tc.cube;
            v = [0.5 0 -0.2];
            t = 0.4;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [0 0 1], "Velocities", v), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Position", [0 0 1], "Velocities", v)};
            for k = 1:2
                b = bodies{k};
                rest = b.CurrentVertices;
                n = size(rest, 1);
                sim = phx.Simulation({b}, "Gravity", [0 0 0]);
                tc.addTeardown(@() tc.deleteIfValid(sim));
                sim.step(t, 80, -1);
                tc.verifyEqual(b.CurrentVertices, rest + v*t, "AbsTol", 1e-4, class(b) + " moves at v.");
                tc.verifyEqual(b.CurrentVelocities, repmat(v, n, 1), "AbsTol", 1e-4, class(b));
                delete(sim);
                tc.verifyEqual(b.CurrentVelocities, repmat(v, n, 1), "AbsTol", 1e-4, class(b) + " after the run.");
                tc.verifyEqual(b.Velocities, repmat(v, size(V, 1), 1), class(b) + " keeps its Velocities.");
                b.Velocities = [0 0 0];
                tc.verifyEqual(b.CurrentVelocities, repmat(v, n, 1), "AbsTol", 1e-4, ...
                    class(b) + ": the last state stays until the rest shape changes.");
                b.Position = [0 0 2];
                tc.verifyEqual(b.CurrentVelocities, zeros(n, 3), class(b));
            end
        end

        function turnedBodiesMoveAlongTheirAxes(tc)
            % A body turned a quarter about z and given Velocities along its
            % x axis moves along world y
            tc.requireEngine;
            [V, F] = tc.cube;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V))};
            for k = 1:2
                b = bodies{k};
                set(b, "Position", [0 0 1], "EulerAngles", [0 0 pi/2], "Velocities", [1 0 0]);
                rest = b.CurrentVertices;
                sim = phx.Simulation({b}, "Gravity", [0 0 0]);
                tc.addTeardown(@() tc.deleteIfValid(sim));
                sim.step(0.2, 40, -1);
                tc.verifyEqual(mean(b.CurrentVertices) - mean(rest), [0 0.2 0], "AbsTol", 1e-4, class(b));
                tc.verifyEqual(mean(b.CurrentVelocities), [0 1 0], "AbsTol", 1e-4, class(b));
                delete(sim);
            end
        end

        function spinningFlexibleBodyKeepsItsShape(tc)
            % Velocities of a rigid turn spin a flexible body about its
            % centre without straining it: after a second at pi/2 rad/s it
            % has turned by a quarter, its shape kept. (The axis wobbles a
            % little: the masses lumped at the vertices of a Delaunay mesh
            % of a cube are not symmetric about z.)
            tc.requireEngine;
            V = tc.cube;
            f = phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "YoungsModulus", 1e7, ...
                "Velocities", cross(repmat([0 0 pi/2], 8, 1), V));
            rest = f.CurrentVertices;
            sim = phx.Simulation({f}, "Gravity", [0 0 0]);
            tc.addTeardown(@() tc.deleteIfValid(sim));
            sim.step(1, 400, -1);
            X = f.CurrentVertices;
            tc.verifyEqual(mean(X), [0 0 0], "AbsTol", 1e-9, "The centre stays.");
            distances = @(P) vecnorm(permute(P, [1 3 2]) - permute(P, [3 1 2]), 2, 3);
            tc.verifyEqual(distances(X), distances(rest), "AbsTol", 1e-4, "The shape is kept.");
            [U, ~, W] = svd(rest'*X);
            R = W*diag([1 1 sign(det(W*U'))])*U';
            tc.verifyEqual(acos((trace(R) - 1)/2), pi/2, "RelTol", 0.01, "A quarter turn.");
        end

        function badVelocitiesLeaveTheBodyFree(tc)
            % Velocities that no longer fit the mesh fail when a simulation
            % creates the body and leave nothing behind: with fitting ones,
            % a new simulation creates and moves it
            tc.requireEngine;
            [V, F] = tc.cube;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F, "Velocities", ones(8, 3)), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Velocities", ones(8, 3))};
            ids = ["phx:SoftBody:sizeMismatch" "phx:FlexibleBody:sizeMismatch"];
            for k = 1:2
                b = bodies{k};
                b.Vertices = [V; 0 0 0];   % one more vertex, in the middle
                if k == 2
                    b.Tetrahedra = delaunay(b.Vertices);
                end
                rest = b.CurrentVertices;
                tc.verifyError(@() phx.Simulation({b}, "Gravity", [0 0 0]), ids(k));
                b.Velocities = [0 0 1];
                sim = phx.Simulation({b}, "Gravity", [0 0 0]);
                tc.addTeardown(@() tc.deleteIfValid(sim));
                sim.step(0.2, 40, -1);
                tc.verifyEqual(mean(b.CurrentVertices) - mean(rest), [0 0 0.2], "AbsTol", 1e-3, class(b));
                delete(sim);
            end
        end

        function lastStateIsNotSavedWithTheBody(tc)
            % A body loaded from a MAT file reads its rest shape and initial
            % velocities, as a new simulation starts from them
            tc.requireEngine;
            [V, F] = tc.cube;
            bodies = {phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [0 0 1], "Velocities", [1 0 0]), ...
                phx.FlexibleBody([], "Vertices", V, "Tetrahedra", delaunay(V), "Position", [0 0 1], "Velocities", [1 0 0])};
            file = [tempname '.mat'];
            tc.addTeardown(@() delete(file));
            for k = 1:2
                b = bodies{k};
                rest = b.CurrentVertices;
                sim = phx.Simulation({b}, "Gravity", [0 0 0]);
                tc.addTeardown(@() tc.deleteIfValid(sim));
                sim.step(0.1, 20, -1);
                delete(sim);
                tc.assertGreaterThan(mean(b.CurrentVertices(:, 1)), 0.05, class(b) + " moved.");
                save(file, "b");
                S = load(file);
                tc.verifyEqual(S.b.CurrentVertices, rest, "AbsTol", 1e-12, class(b));
                tc.verifyEqual(S.b.CurrentVelocities, repmat([1 0 0], size(rest, 1), 1), class(b));
            end
        end

        function weldHoldsTheOverlappedVertices(tc)
            % A static slab over the top face of the cube holds its four
            % top vertices, and the hanging cube stays up
            tc.requireEngine;
            [V, F] = tc.cube;
            s = phx.SoftBody([], "Vertices", V, "Faces", F, "Position", [0 0 1], "Compliance", 1e-4);
            slab = tc.spawnBody([0 0 1 + tc.Half], "Type", "static", "Shape", {"Box", "Size", [1 1 0.2]});
            w = phx.IntersectionWeld(s, slab);
            sim = tc.simulate({slab, s});
            sim.step(0.5, 100, -1);
            tc.verifyEqual(w.VertexCount, 4);
            tc.verifyGreaterThan(min(s.CurrentVertices(:, 3)), 0.4, "The weld must hold the cube up.");
        end

        function plasticBeamKeepsItsBend(tc)
            % Two cantilevers sag under their weight, one of them given a
            % yield stress below its bending stress during the run; when
            % gravity goes off, the elastic one springs back and the
            % plastic one keeps part of its sag, where PlasticStrain shows
            % it has yielded
            tc.requireEngine;
            wall = tc.spawnBody([-0.07 0 1], "Type", "static", "Shape", {"Box", "Size", [0.2 1 0.4]});
            beams = cell(1, 2);
            for k = 1:2
                beams{k} = phx.FlexibleBody([], "Shape", {"Box", "Size", [0.56 0.06 0.05], "ElementResolution", 1}, ...
                    "Position", [0.25 0.3*(k - 1.5) 1], "YoungsModulus", 1e7, "LinearDamping", 5);
                phx.IntersectionWeld(beams{k}, wall);
            end
            [elastic, plastic] = beams{:};
            sim = tc.simulate([{wall} beams]);
            plastic.YieldStress = 5e4;
            plastic.HardeningModulus = 1e5;
            sim.step(1.5, 300, -1);
            tip = abs(elastic.Vertices(:, 1) - max(elastic.Vertices(:, 1))) < 1e-9;
            sag = @(b) 1 - mean(b.CurrentVertices(tip, 3));
            tc.assertGreaterThan(sag(plastic), sag(elastic), "The yielding beam must sag more.");
            sim.Gravity = [0 0 0];
            sim.step(1.5, 300, -1);
            tc.verifyLessThan(abs(sag(elastic)), 1e-3, "The elastic beam must spring back.");
            tc.verifyGreaterThan(sag(plastic), 0.01, "The plastic beam must keep part of its sag.");
            tc.verifyEqual(elastic.PlasticStrain, zeros(size(elastic.CurrentVertices, 1), 1));
            tc.verifySize(plastic.PlasticStrain, [size(plastic.CurrentVertices, 1) 1]);
            tc.verifyGreaterThan(max(plastic.PlasticStrain), 0, "The plastic beam must have yielded.");
        end

        function rigidCopyKeepsMassAndMomentum(tc)
            % copyAsRigidBody of a flexible body spinning without gravity
            % gives a body of its mass and present volume, joined to the
            % simulation, with its momentum and its angular momentum (of
            % the vertex masses as the engine lumps them); the flexible body
            % stays. Without its velocity the copy is at rest, and it can
            % stay out of the simulation.
            tc.requireEngine;
            flex = phx.FlexibleBody([], "Shape", {"Box", "Size", [0.4 0.1 0.06], "ElementResolution", 1}, ...
                "Position", [0 0 1], "EulerAngles", [0.3 0.2 0.5], "YoungsModulus", 1e6);
            P = flex.Vertices;   % a drift and a spin, in the body frame
            flex.Velocities = [0.2 -0.1 0.3] + cross(repmat([0.5 1 3], size(P, 1), 1), P - mean(P), 2);
            sim = tc.simulate({flex});
            sim.Gravity = [0 0 0];
            sim.step(0.3, 60, -1);

            [V, T] = phx.internal.Geometry.quadraticTetrahedra(flex.Vertices, flex.Tetrahedra);
            v = phx.internal.Geometry.tetrahedraVolumes(V, T);
            m = accumarray(T(:), reshape(v.*[repmat(1/36, 1, 4) repmat(4/27, 1, 6)], [], 1));
            M = flex.Mass;
            m = M*m/sum(m);
            X = flex.CurrentVertices;
            W = flex.CurrentVelocities;
            centre = sum(m.*X)/M;

            lastwarn("");
            body = flex.copyAsRigidBody;
            tc.verifyEmpty(lastwarn, "The copy must draw without warnings.");
            tc.verifyTrue(isvalid(flex), "The flexible body must stay.");
            tc.verifyNotEmpty(body.ObjectHandle, "The copy must join the simulation.");
            tc.verifyEqual(body.Mass, M, "RelTol", 1e-12);
            tc.verifyEqual(body.Volume, flex.Volume, "RelTol", 0.02);
            tc.verifyEqual(body.LinearVelocity, sum(m.*W)/M, "RelTol", 1e-6);   % float in the engine
            R = body.Orientation;
            c = body.Position + body.CenterOfMass*R';
            L = (R*diag(body.Inertia)*R'*body.AngularVelocity')' + M*cross(c - centre, body.LinearVelocity);
            tc.verifyEqual(L, sum(cross(m.*(X - centre), W, 2)), "RelTol", 1e-6, "The angular momentum must stay.");

            still = flex.copyAsRigidBody(KeepVelocity=false, AddToSimulation=false);
            tc.verifyEqual([still.LinearVelocity still.AngularVelocity], zeros(1, 6));
            tc.verifyEmpty(still.ObjectHandle, "This copy must stay out of the simulation.");
            delete(still);
            delete(flex);
            sim.step(0.1, 20, -1);
            tc.verifyEqual(body.LinearVelocity, sum(m.*W)/M, "RelTol", 1e-6, "The copy flies on.");
        end
    end

    methods (Access = private)
        function [V, F] = cube(tc)
            [x, y, z] = ndgrid([-1 1]*tc.Half);
            V = [x(:) y(:) z(:)];
            F = convhull(V);
        end

        function b = floor(tc)
            b = tc.spawnBody([0 0 -0.5], "Type", "static", "Shape", {"Box", "Size", [4 4 1]});
        end

        function sim = simulate(tc, objects)
            sim = phx.Simulation(objects);
            tc.addTeardown(@() tc.deleteIfValid(sim));
        end
    end

end
