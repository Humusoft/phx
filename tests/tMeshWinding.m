classdef tMeshWinding < PhxTestCase
%tMeshWinding One winding convention for a mesh from every source.
%
%   A triangle mesh is wound counterclockwise seen from outside: the
%   convention of STL, OBJ and PLY, and the one the engine takes for a
%   concave envelope, whose closed mesh collides only from the front of its
%   triangles (tEngineProtocol/concaveCubeComesToRest). One wedge, written
%   by the convention of each source - Vertices/Faces data, STL and PLY
%   with Z up, OBJ with Y up - has to reach PHX as the same solid: in the
%   same place and not mirrored, wound outwards in the primitives the engine
%   reads its faces from, and solid on the side its outside faces.
%
%   See also phx.shape.Mesh, phx.internal.readMesh, tReadPly, tEngineProtocol

%   Copyright 2026 HUMUSOFT s.r.o.

    properties (TestParameter)
        Source = {"data", "stl", "obj", "ply"}
    end

    properties (Constant)
        % A right-angled wedge: legs of 2 m along X and Y, 0.2 m thick, its
        % top at z = 0, set off the origin so that a mirror would show
        Offset = [0.3 0.2 0]
        Thickness = 0.2
    end

    methods (Test)
        function sourceGivesTheSameSolid(tc, Source)
            % The solid integrated, not its bounding box (0.8 m^3), and its
            % centre where the source puts it, not mirrored (STL keeps single
            % precision)
            [volume, ~, center] = tc.wedgeShape(Source).computeVolume;
            tc.verifyEqual(volume, 0.4, "RelTol", 1e-6);
            tc.verifyEqual(center, [2/3 2/3 -tc.Thickness/2] + tc.Offset, "AbsTol", 1e-6);
        end
    end

    methods (Test, TestTags = {'Graphics'})
        function drawnFacesWindOutwards(tc, Source)
            % Mesh.createBody gives the engine the faces it reads back from
            % the drawn primitive, in plain axes and in the Viewer's
            % world-primitive drawing alike
            ax = tc.prepareAxes;
            for viewer = [false true]
                setappdata(ax, "phxAxes", viewer);
                b = phx.Body(ax, "Type", "static", "Shape", tc.wedgeShape(Source));
                ph = phx.internal.PrimitiveHelper(tc.shapePrimitive(b));
                F = reshape(ph.LinearizedFaces, 3, [])';
                tc.verifyEqual(tMeshWinding.signedVolume(double(ph.Vertices), F), 0.4, "RelTol", 1e-6, ...
                    "Wound outwards" + string(repmat(" in the Viewer", 1, viewer)) + ".");
                delete(b);
            end
        end
    end

    methods (Test, TestTags = {'Engine', 'Graphics'})
        function ballRestsOnTheTop(tc, Source)
            % A ball dropped on the concave wedge comes to rest on its top
            % face, not on the bottom face from inside the wedge
            tc.verifyEqual(tc.restHeight(tc.wedgeShape(Source)), 0.1, "AbsTol", 0.005);
        end

        function flipFacesTurnsTheWedgeInsideOut(tc)
            % FlipFaces reverses the winding the engine takes: the ball
            % drops through the top and rests on the bottom from inside
            tc.verifyEqual(tc.restHeight(tc.wedgeShape("data", "FlipFaces", true)), ...
                0.1 - tc.Thickness, "AbsTol", 0.005);
        end
    end

    methods (Access = private)
        function shape = wedgeShape(tc, source, varargin)
            % The wedge as a concave Mesh read from the given source
            [V, F] = tMeshWinding.wedge;
            switch source
                case "data"
                    from = {"Vertices", V, "Faces", F};
                case "stl"
                    from = {"Source", tc.writeSTL("wedge.stl", V, F)};
                case "obj"
                    % Y up: OBJ (x, y, z) is PHX (x, -z, y)
                    W = [V(:, 1), V(:, 3), -V(:, 2)];
                    text = join([compose("v %.17g %.17g %.17g", W); compose("f %d %d %d", F)], newline);
                    from = {"Source", tc.writeTextFile("wedge.obj", text)};
                case "ply"
                    header = ["ply"; "format ascii 1.0"; "element vertex " + size(V, 1); ...
                        "property double x"; "property double y"; "property double z"; ...
                        "element face " + size(F, 1); "property list uchar int vertex_indices"; "end_header"];
                    text = join([header; compose("%.17g %.17g %.17g", V); compose("3 %d %d %d", F - 1)], newline);
                    from = {"Source", tc.writeTextFile("wedge.ply", text)};
            end
            shape = phx.shape.Mesh(from{:}, "Centered", false, "Envelope", "concave", varargin{:});
        end

        function z = restHeight(tc, shape)
            % Height of a ball of radius 0.1 dropped onto the static shape
            % above the inside of the wedge's footprint
            tc.requireEngine;
            ax = tc.prepareAxes;
            floor = phx.Body(ax, "Type", "static", "Shape", shape);
            ball = phx.Body(ax, "Position", [0.5 0.5 0.15] + tc.Offset, "Shape", {"Sphere", "Radius", 0.1});
            sim = phx.Simulation([floor ball]);
            tc.addTeardown(@() PhxTestCase.deleteIfValid(sim));
            sim.step(1, 200, -1);
            z = ball.Position(3);
        end
    end

    methods (Static, Access = private)
        function [V, F] = wedge()
            % Outward-wound wedge: the triangle (0,0) (2,0) (0,2) from
            % z = -Thickness to z = 0, moved by Offset
            h = tMeshWinding.Thickness;
            V = [0 0 -h; 2 0 -h; 0 2 -h; 0 0 0; 2 0 0; 0 2 0] + tMeshWinding.Offset;
            F = [1 3 2; 4 5 6; 1 2 5; 1 5 4; 2 3 6; 2 6 5; 3 1 4; 3 4 6];
            assert(tMeshWinding.signedVolume(V, F) > 0);
        end

        function v = signedVolume(V, F)
            v = sum(dot(cross(V(F(:, 1), :), V(F(:, 2), :), 2), V(F(:, 3), :), 2))/6;
        end
    end
end
