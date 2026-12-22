classdef Mesh < phx.base.Shape
%phx.shape.Mesh Triangular mesh shape imported from a file or built from data
%
%   A general triangular-mesh shape whose geometry is either loaded from a
%   file (the Source property) or supplied directly as data (the Vertices,
%   Normals, Faces and UV properties). Supported file formats are STL,
%   Wavefront OBJ and Stanford PLY; an OBJ file is loaded as a single body
%   with all of its objects and materials merged (use phx.assembly.import to
%   turn a multi-object OBJ into separate bodies). OBJ textures and diffuse
%   colors are taken automatically from the referenced .mtl materials. An
%   OBJ is Y-up: it is turned a quarter turn about X into Z-up, a point
%   (x, y, z) of the file to (x, -z, y), without mirroring. A PLY
%   file loads as a single mesh; its per-vertex color is averaged into one
%   diffuse color (per-vertex color is not rendered).
%
%   A Texture set on a mesh without texture coordinates (STL, or a file or
%   data with no UVs) is box-projected: each face takes the image projected
%   along the axis closest to its normal, the whole image spanning the
%   largest extent of the mesh. A noise-like texture (such as the built-in
%   "stone") best hides the jumps where neighboring faces change axis.
%
%   The mesh can be scaled (Scale), centered on its bounding box
%   (Centered) and, for STL, decimated (Details).
%
%   The collision shape is selected by the Envelope property:
%     "box", "cylinder", "sphere" - a bounding primitive fitted to the mesh
%        (cylinder and sphere keep rolling bodies smooth, unlike a hull); the
%        cylinder is aligned along the Axis property ("x", "y" or "z"),
%     "convex"  - the convex hull of the mesh (the default),
%     "concave" - the exact triangle mesh, which keeps cavities and holes at
%        a higher collision cost than a hull; closed, it collides only from
%        the front of its triangles. Every source arrives wound outwards, so
%        set FlipFaces to reverse the winding only for a file that is itself
%        wound inwards.
%   The volume and its moments (which the density of the body turns into
%   mass properties) are computed from the mesh, falling back to the
%   bounding box for non-solid meshes.
%
%   As the Shape of a phx.FlexibleBody, a solid mesh is filled with
%   tetrahedra on a grid that divides its bounding box
%   (generateVolumetricMesh); as the Shape of a phx.SoftBody, it is covered
%   with the boundary of that mesh (generateSurfaceMesh). The
%   ElementResolution sets how fine they are. Parts thinner than a cell are
%   left out, so a thin-walled part is best meshed by a dedicated tool.
%
%   phx.shape.Mesh() creates a shape with default parameters.
%
%   phx.shape.Mesh(Name, Value, ...) creates a shape and sets property
%   values according to the given name-value pairs.
%
%   See also phx.Body, phx.FlexibleBody, phx.SoftBody, phx.assembly.import,
%   phx.shape.Box

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> interface methods keep their full argument lists

    properties (Access = private, Transient)
        % Loaded mesh: struct with a groups(name, submeshes) field. Held only
        % as scratch for drawing, the volume and the meshes - the geometry
        % itself is carried by the graphics primitives, so it is not
        % persisted.
        Data
    end

    properties (Access = private)
        BBox
        Center
    end

    properties
        % Scale factors [x y z], or a scalar for uniform scaling; a negative
        % factor mirrors the mesh along that axis
        Scale (1, 3) double {mustBeFinite, mustBeNonzero} = [1 1 1]

        % Move the origin to the center of the shape's bounding box
        Centered (1, 1) logical = true

        % Collision envelope: bounding "box", "cylinder" or "sphere",
        % "convex" hull, or "concave" triangle mesh
        Envelope {mustBeMember(Envelope, ["box", "cylinder", "sphere", "convex", "concave"])} = "convex"

        % Reverse triangle winding of the "concave" collision mesh
        FlipFaces (1, 1) logical = false

        % Axis of the "cylinder" collision envelope
        Axis {mustBeMember(Axis, ["x", "y", "z"])} = "z"

        % Resolution of the meshes of flexible and soft bodies: the number
        % of cells across the longest side of the bounding box, the other
        % sides cut into cells as close to cubes as whole numbers allow, or
        % the numbers of cells along X, Y and Z (1x3). Parts thinner than
        % about a cell are left out of the meshes.
        ElementResolution (1, :) double {mustBeResolution} = 24
    end

    properties (Dependent, SetAccess = private)
        % Numbers of cells along X, Y and Z that ElementResolution gives
        ElementDivisions (1, 3) double
    end

    properties (Transient)
        % Source file name (.stl, .obj or .ply)
        Source (1, 1) string

        % Keep only this named OBJ object/group (default: all, merged)
        Group (1, 1) string

        % Fraction of the faces an STL mesh keeps after decimation (0-1,
        % 1 keeps them all)
        Details (1, 1) double = 1

        % Matrix Nx3 of vertices (direct geometry input)
        Vertices (:, 3) double

        % Matrix Nx3 of vertex normals (direct geometry input)
        Normals (:, 3) double

        % Matrix Mx3 of vertex indices (direct geometry input)
        Faces (:, 3) double

        % Matrix Nx2 of vertex texture coordinates (direct geometry input);
        % u runs along the image columns, v down its rows from the top
        UV (:, 2) double
    end

    methods
        function obj = Mesh(Options)
            arguments
                Options.?phx.shape.Mesh
            end

            % Process input arguments
            obj = phx.internal.applyArguments(Options, obj);
            if isnan(obj.Color(1))
                obj.Color = phx.base.Shape.newColor;
            end

            % Assemble the mesh (from a file or from the supplied data) once
            % all options are known, so the argument order does not matter
            obj = obj.build;
        end

        function drawTo(obj, target)
            for g = 1:numel(obj.Data.groups)
                subs = obj.Data.groups(g).submeshes;
                for s = 1:numel(subs)
                    obj.drawSubmesh(target, subs(s));
                end
            end
        end

        function [volume, inertia, center] = computeVolume(obj)
            % Integrate the solid where it is drawn. Centered moves the origin
            % to the center of the bounding box for display, and the center of
            % volume has to follow: integrating the raw vertices instead puts
            % it where the model sits in the source file. The moments are
            % about the center of volume.
            [V, F] = obj.placedGeometry;
            [volume, ~, Icm, center] = phx.internal.Geometry.meshMass(V, F, 1);
            inertia = Icm([1 5 9]);
            if ~(volume > 0) || any(~isfinite(inertia)) || any(inertia <= 0) || any(~isfinite(center))
                % Non-solid or open mesh: fall back to the bounding box; a
                % flat one (a plane, a floor) as a box a thousandth of its
                % largest side thick, so that its mass stays positive
                s = obj.BBox.*abs(obj.Scale);
                s = max(s, 1e-3*max(s));
                volume = s(1)*s(2)*s(3);
                q = s.^2;
                inertia = [q(2) + q(3), q(1) + q(3), q(1) + q(2)]*volume/12;
                if obj.Centered
                    center = [0 0 0];
                else
                    center = obj.Center.*obj.Scale;
                end
            end
        end

        function value = get.ElementDivisions(obj)
            r = obj.ElementResolution;
            if isscalar(r)
                s = obj.BBox.*abs(obj.Scale);
                value = max(1, round(s*r/max(s)));
            else
                value = r;
            end
        end

        function [V, T] = generateVolumetricMesh(obj)
        %generateVolumetricMesh Returns a mesh of tetrahedra that fills the solid.
        %
        %   [V, T] = generateVolumetricMesh(mesh) returns a mesh of
        %   tetrahedra that fills the solid the triangle mesh bounds, as
        %   phx.FlexibleBody takes it: its vertices V (Nx3, in the shape
        %   frame) and its quadratic tetrahedra T (Kx10 vertex indices: the
        %   corners, of positive volume, then the vertices in the middles of
        %   the edges 12 23 13 14 24 34). The bounding box is cut into a
        %   grid of ElementDivisions cells, each split into six tetrahedra;
        %   those inside are kept, the grid vertices next to the surface
        %   moved onto it, and the middles of the edges on the surface too.
        %   A hole in the triangle mesh or faces wound either way do not
        %   matter. The mesh is meant for solid parts: a part thinner than
        %   about a cell is left out, and a mesh that is thinner than a cell
        %   everywhere is the error phx:Mesh:tooThin. A thin-walled part is
        %   best meshed by a dedicated tool, such as PDE Toolbox.
        %
        %   See also phx.FlexibleBody, phx.shape.Mesh.ElementResolution,
        %   phx.base.Shape.generateSurfaceMesh

            [S, F] = obj.placedGeometry;
            [V, T] = phx.internal.Geometry.filledTetrahedra(S, F, obj.ElementDivisions);
            if isempty(T)
                cells = max(obj.BBox.*abs(obj.Scale)./obj.ElementDivisions);
                thickness = meshThickness(S, F);
                error("phx:Mesh:tooThin", ...
                    "No part of the mesh is as thick as the cells of its ElementResolution (%g across, the walls about %g thick), so no tetrahedra fill it. " + ...
                    "Give ElementResolution at least %d, or mesh a thin-walled part with a dedicated tool, such as PDE Toolbox, and give the flexible body that Mesh.", ...
                    cells, thickness, ceil(max(obj.BBox.*abs(obj.Scale))/thickness));
            end
        end
    end

    methods (Access = {?phx.base.Shape, ?phx.base.Object})
        function eh = createBody(obj, body, primitive)
            bsize = (obj.BBox.*abs(obj.Scale))/2; % half-extents
            switch obj.Envelope
                case "box"
                    eh = phxEngine('add', body.WorldHandle, 'box', body.TypeID, bsize, body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
                case "cylinder"
                    % Bounding cylinder: the larger cross extent as its radius
                    along = obj.Axis == ["x" "y" "z"];
                    eh = phxEngine('add', body.WorldHandle, 'cylinder', body.TypeID, max(bsize(~along)), 2*bsize(along), char(obj.Axis), body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
                case "sphere"
                    eh = phxEngine('add', body.WorldHandle, 'sphere', body.TypeID, max(bsize), body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
                case "convex"
                    vertices = obj.gatherVertices(body)';
                    eh = obj.createHullBody(body, vertices);
                case "concave"
                    [V, F] = obj.gatherMesh(body);
                    if obj.FlipFaces
                        F = fliplr(F);
                    end
                    eh = obj.createTrimeshBody(body, V', F');
            end
        end
    end

    methods (Access = private)
        function obj = build(obj)
            if strlength(obj.Source) > 0
                obj.Data = phx.internal.readMesh(obj.Source, obj.Details);
                if strlength(obj.Group) > 0
                    keep = [obj.Data.groups.name] == obj.Group;
                    if ~any(keep)
                        error("phx:Mesh:unknownGroup", "The mesh '%s' has no object named '%s'.", obj.Source, obj.Group);
                    end
                    obj.Data.groups = obj.Data.groups(keep);
                end
            elseif ~isempty(obj.Vertices)
                if isempty(obj.Faces)
                    error("phx:Mesh:missingFaces", "A data mesh requires the Faces property along with Vertices.");
                end
                sub.vertices = obj.Vertices;
                sub.faces = obj.Faces;
                if ~isempty(obj.Normals)
                    sub.normals = obj.Normals;
                else
                    sub.normals = [];
                end
                sub.uv = obj.UV;
                sub.color = [];
                sub.texture = "";
                obj.Data.groups = struct('name', "", 'submeshes', sub);
            else
                obj.Data.groups = struct('name', "", 'submeshes', struct('vertices', {}, 'faces', {}, 'normals', {}, 'uv', {}, 'color', {}, 'texture', {}));
            end
            obj = obj.computeBounds;
        end

        function obj = computeBounds(obj)
            % Overall bounding box over every submesh of every group
            V = obj.mergedGeometry;
            if isempty(V)
                obj.BBox = [0 0 0];
                obj.Center = [0 0 0];
            else
                [pmin, pmax] = bounds(V);
                obj.Center = (pmin + pmax)/2;
                obj.BBox = pmax - pmin;
            end
        end

        function drawSubmesh(obj, target, sm)
            if obj.Centered
                vertices = (sm.vertices - obj.Center).*obj.Scale;
            else
                vertices = sm.vertices.*obj.Scale;
            end

            % A negative scale factor mirrors the mesh, which turns it inside out
            faces = sm.faces;
            if prod(obj.Scale) < 0
                faces = fliplr(faces);
            end
            if isempty(sm.normals)
                tri = triangulation(faces, vertices);
                if obj.Style == "flat"
                    normals = tri.faceNormal;
                else
                    normals = tri.vertexNormal;
                end
            else
                % Normals transform with the inverse transpose of the scaling
                normals = sm.normals./obj.Scale;
                normals = normals./vecnorm(normals, 2, 2);
            end

            % Per-submesh appearance: OBJ material color/texture, with the
            % shape Color/Texture as the fallback and manual override
            clrShape = obj.Color;
            obj.Color = obj.submeshColor(sm);
            texture = obj.submeshTexture(sm);
            uvs = sm.uv;
            if isempty(uvs) && ~isempty(texture)
                [vertices, faces, normals, uvs] = obj.boxProjection(vertices, faces, normals);
            end

            primitive = obj.drawMesh(target, vertices, normals, faces, uvs, texture);
            setappdata(primitive, "phxShape", obj);
            obj.Color = clrShape;
        end

        function clr = submeshColor(obj, sm)
            if ~isempty(sm.color)
                clr = sm.color;
            else
                clr = obj.Color;
            end
        end

        function texture = submeshTexture(obj, sm)
            % A material texture wins where the mesh has UVs for it; a
            % manually set Texture fills in everywhere else, box-projected
            % where the mesh has no UVs
            if ~isempty(sm.uv) && strlength(sm.texture) > 0
                texture = phx.base.Shape.loadTexture(sm.texture);
            else
                texture = obj.getTexture;
            end
        end

        function [V, F, N, T] = boxProjection(obj, V, F, N)
            % Box-projected UVs of a submesh that has none. The axes follow
            % the drawn normals, which face outwards whatever the winding,
            % and the image spans the largest extent of the whole shape, so
            % all submeshes share one projection.
            perVertex = isequal(size(N), size(V));
            if perVertex
                FN = N(F(:, 1), :) + N(F(:, 2), :) + N(F(:, 3), :);
            else
                FN = N;
            end
            if obj.Centered
                center = [0 0 0];
            else
                center = obj.Center.*obj.Scale;
            end
            span = max(obj.BBox.*abs(obj.Scale));
            [V, F, T, idx] = phx.internal.Geometry.boxUV(V, F, span, Center = center, Normals = FN);
            if perVertex
                N = N(idx, :);
            end
        end

        function [V, F] = placedGeometry(obj)
            % The merged geometry where it is drawn: centered, scaled, and
            % wound back where a mirror turned it
            [V, F] = obj.mergedGeometry;
            if obj.Centered
                V = V - obj.Center;
            end
            V = V.*obj.Scale;
            if prod(obj.Scale) < 0
                F = fliplr(F); % mirrored, see drawSubmesh
            end
        end

        function [V, F] = mergedGeometry(obj)
            V = zeros(0, 3);
            F = zeros(0, 3);
            for g = 1:numel(obj.Data.groups)
                subs = obj.Data.groups(g).submeshes;
                for s = 1:numel(subs)
                    F = [F; subs(s).faces + size(V, 1)]; %#ok<AGROW>
                    V = [V; subs(s).vertices]; %#ok<AGROW>
                end
            end
        end

        function V = gatherVertices(obj, body)
            % Collision vertices read back from the body's own mesh
            % primitives, so they survive a save/load round-trip
            V = zeros(0, 3);
            for ch = obj.meshPrimitives(body)
                ph = phx.internal.PrimitiveHelper(ch);
                V = [V; ph.Vertices]; %#ok<AGROW>
            end
        end

        function [V, F] = gatherMesh(obj, body)
            V = zeros(0, 3);
            F = zeros(0, 3);
            for ch = obj.meshPrimitives(body)
                ph = phx.internal.PrimitiveHelper(ch);
                lf = ph.LinearizedFaces;
                F = [F; reshape(lf, 3, [])' + size(V, 1)]; %#ok<AGROW>
                V = [V; ph.Vertices]; %#ok<AGROW>
            end
        end

        function prims = meshPrimitives(~, body)
            % The body carries a single shape, so every child primitive that
            % was tagged with phxShape is one of this mesh's submeshes
            children = body.Graphics.Children;
            keep = false(size(children));
            for i = 1:numel(children)
                keep(i) = ~isempty(getappdata(children(i), "phxShape"));
            end
            prims = reshape(children(keep), 1, []);
        end
    end

    methods (Static, Hidden)
        function obj = fromGroup(group, Options)
        %fromGroup Build a mesh from a pre-parsed readMesh group (internal).
        %   Used by phx.assembly.import to turn one OBJ object into a body
        %   without re-reading the file. Options are the usual name-value
        %   pairs (Envelope, Scale, Centered, ...).
            arguments
                group
                Options.?phx.shape.Mesh
            end
            args = namedargs2cell(Options);
            obj = phx.shape.Mesh(args{:});
            obj.Data.groups = group;
            obj = obj.computeBounds;
        end
    end

end

function t = meshThickness(S, F)
%meshThickness Typical thickness of the solid a triangle mesh bounds
%   The median, weighted by area, of the distances that rays sent inwards
%   from about 400 points spread evenly over the surface travel to the next
%   face; NaN when none comes back.
    a = S(F(:, 1), :);
    b = S(F(:, 2), :);
    c = S(F(:, 3), :);
    normal = cross(b - a, c - a, 2);
    area = vecnorm(normal, 2, 2)/2;
    if sum(dot((a + b + c)/3, normal, 2)) < 0
        normal = -normal;                       % faces wound inwards
    end
    cumulative = cumsum(area)/sum(area);
    pick = arrayfun(@(x) find(cumulative >= x, 1), ((1:400)' - 0.5)/400);
    origin = (a(pick, :) + b(pick, :) + c(pick, :))/3;
    direction = -normal(pick, :)./vecnorm(normal(pick, :), 2, 2);
    d = inf(numel(pick), 1);
    e1 = b - a;
    e2 = c - a;
    for k = 1:size(F, 1)
        p = cross(direction, repmat(e2(k, :), numel(pick), 1), 2);
        det = p*e1(k, :)';
        s = origin - a(k, :);
        u = dot(s, p, 2)./det;
        q = cross(s, repmat(e1(k, :), numel(pick), 1), 2);
        v = dot(direction, q, 2)./det;
        along = (q*e2(k, :)')./det;
        hit = det ~= 0 & u >= 0 & v >= 0 & u + v <= 1 & along > 0 & pick ~= k;
        d(hit) = min(d(hit), along(hit));
    end
    ok = isfinite(d);
    t = NaN;
    if any(ok)
        [d, order] = sort(d(ok));
        weight = area(pick(ok));
        weight = cumsum(weight(order))/sum(weight);
        t = d(find(weight >= 0.5, 1));
    end
end

function mustBeResolution(value)
%mustBeResolution Validates ElementResolution: one or three positive whole numbers
    if ~any(numel(value) == [1 3]) || any(value ~= round(value)) || any(value < 1) || any(~isfinite(value))
        error("phx:Mesh:badResolution", ...
            "ElementResolution must be a number of cells across the longest side of the bounding box, or the numbers of cells along X, Y and Z (1x3), whole numbers of at least 1.");
    end
end
