classdef Extrusion < phx.base.Shape
%phx.shape.Extrusion Profile extruded along a spine
%
%   Visual appearance is based on a geometry of a profile extruded along a
%   spine curve.
%
%   Collision shape can be based on convex or concave envelope and mass
%   properties are calculated from the actual triangular mesh.
%
%   As the Shape of a phx.FlexibleBody, the extrusion is filled with a mesh
%   of tetrahedra (generateVolumetricMesh): its profile meshed with
%   triangles and swept along the spine in layers; as the Shape of a
%   phx.SoftBody, it is covered with the boundary of that mesh
%   (generateSurfaceMesh). The ElementResolution sets how fine they are.
%
%   phx.shape.Extrusion() creates a shape with default parameters.
%
%   phx.shape.Extrusion(Name, Value, ...) creates a shape and sets properties
%   values according to given name-value pairs.
%
%   See also phx.Body, phx.FlexibleBody, phx.SoftBody, phx.shape.Revolution

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties
        % Extrusion spine
        % Matrix Nx3 where each row represents one point of the 3D spine curve
        Spine (:, 3)

        % Extrusion profile
        % Matrix Mx2 where each row represent one point of the 2D profile
        % curve. The curve is closed automatically when the first and the last
        % point differ, and reversed when it runs clockwise, so neither the
        % closing point nor the direction is the caller's concern. It must not
        % intersect itself, and an open outline is not supported - use
        % phx.shape.Mesh for a shell with no volume.
        Profile (:, 2) double

        % Profile scale
        % Can be 2-elements vector or matrix Nx2 with custom 2D scale
        % defined for each point of the spine.
        Scale (:, 2) = [1 1]

        % Modeling axis of the extrusion
        Axis {mustBeMember(Axis, ["x", "y", "z"])} = "z"

        % Collision envelope: "convex" hull or "concave" triangle mesh
        Envelope {mustBeMember(Envelope, ["convex", "concave"])} = "convex"

        % Resolution of the meshes of flexible and soft bodies: the number
        % of cells across the typical thickness of the profile (the median
        % of its thickness, at its mean Scale), with layers about as long
        % along the spine; or that number and the number of layers along
        % the whole spine (1x2). A thin profile makes the cells small, so a
        % long, thin one, such as a screw flight, is best given its layers.
        ElementResolution (1, :) double {mustBeResolution} = 2
    end

    methods
        function obj = Extrusion(Options)
            arguments
                Options.?phx.shape.Extrusion
            end

            % Process input arguments
            obj = phx.internal.applyArguments(Options, obj);
            if isnan(obj.Color(1))
                obj.Color = phx.base.Shape.newColor;
            end
        end

        function obj = set.Profile(obj, value)
            % An open outline has no inside, so it has neither a volume to take
            % the mass from nor a side to face; close it and keep the shape a
            % solid. Use phx.shape.Mesh for an open shell. An outline written
            % as cos/sin over linspace(0, 2*pi, n) misses closure by rounding
            % alone - sin(2*pi) is 2e-16, not 0 - so snap a gap that small
            % shut instead of appending a point next to the last one, which
            % would only leave a sliver behind.
            if size(value, 1) > 1
                gap = norm(value(1, :) - value(end, :));
                if gap > 1e-9*max(max(value, [], 1) - min(value, [], 1))
                    value(end + 1, :) = value(1, :);
                elseif gap > 0
                    value(end, :) = value(1, :);
                end
            end

            % Both the vertex normals and the triangle winding follow the
            % direction the outline runs in, so a clockwise one turns the shape
            % inside out: faces lit from within, and a collision mesh that lets
            % another mesh through. Run it counter-clockwise whichever way the
            % caller drew it.
            if size(value, 1) > 2 && sum(value(1:end - 1, 1).*value(2:end, 2) ...
                    - value(2:end, 1).*value(1:end - 1, 2)) < 0
                value = flipud(value);
            end
            obj.Profile = value;
        end

        function drawTo(obj, target)
            [V, N, F, T] = phx.internal.Geometry.extrusion(obj.Spine, obj.Scale, obj.Profile, true, true);
            [V, N] = phx.internal.Geometry.switchZAxis(obj.Axis, V, N);
            primitive = obj.drawMesh(target, V, N, F, T, obj.getTexture);
            setappdata(primitive, "phxShape", obj);
        end

        function [volume, inertia, center] = computeVolume(obj)
            [V, ~, F] = phx.internal.Geometry.extrusion(obj.Spine, obj.Scale, obj.Profile, true, true);
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
            [volume, ~, Icm, center] = phx.internal.Geometry.meshMass(V, F, 1);
            inertia = Icm([1 5 9]);
        end

        function [V, T] = generateVolumetricMesh(obj)
        %generateVolumetricMesh Returns a mesh of tetrahedra that fills the extrusion.
        %
        %   [V, T] = generateVolumetricMesh(extrusion) returns a mesh of
        %   tetrahedra that fills the extrusion, as phx.FlexibleBody takes
        %   it: its vertices V (Mx3, in the shape frame) and its quadratic
        %   tetrahedra T (Kx10 vertex indices: the corners, of positive
        %   volume, then the vertices in the middles of the edges 12 23 13
        %   14 24 34). The profile is filled with triangles as
        %   ElementResolution sets, its corners kept, and swept along the
        %   spine in layers, a layer at every sharp bend of the spine; each
        %   triangle swept over a layer is split into three tetrahedra.
        %   The layers lie on the rings that the drawing joins, and the
        %   middles of the edges follow the spine and the outline of the
        %   profile. Where a Scale of zero shrinks the profile to a line or
        %   a point, the tetrahedra left without volume are dropped. A spine
        %   that bends more sharply than the profile is wide folds the
        %   extrusion over itself, which is an error.
        %
        %   See also phx.FlexibleBody, phx.shape.Extrusion.ElementResolution

            [spine, scale] = obj.meshSpine;
            profile = obj.Profile;
            loop = profile(1:end - 1, :);
            mid = mean(scale, 1);
            if size(loop, 1) < 3 || ~all(mid > 0) || ~(polyarea(loop(:, 1), loop(:, 2)) > 0)
                error("phx:Extrusion:noSection", ...
                    "The extrusion has no solid to fill with tetrahedra: give it a Profile that encloses an area, a Spine of at least two distinct points and a Scale above zero on average.");
            end
            [~, U, W] = phx.internal.Geometry.spineFrames(spine);

            % The profile filled with triangles at its mean scale, so that
            % the cells are about as large as h along it
            n = obj.ElementResolution;
            h = phx.internal.Geometry.sectionThickness(loop.*mid)/n(1);
            [P, tri] = phx.internal.Geometry.polygonTriangles(loop.*mid, h);
            P = P./mid;
            np = size(P, 1);

            % Layers along the spine at arc lengths about h apart, or as
            % many as given, at least one between sharp bends, which keep
            % theirs
            s = [0; cumsum(vecnorm(diff(spine), 2, 2))];
            d = diff(spine);
            cosine = dot(d(1:end - 1, :), d(2:end, :), 2)./(vecnorm(d(1:end - 1, :), 2, 2).*vecnorm(d(2:end, :), 2, 2));
            bends = [1; find(cosine < cosd(25)) + 1; size(spine, 1)];
            lengths = diff(s(bends));
            if isscalar(n)
                pieces = max(1, round(lengths/h));
            else
                pieces = max(1, round(n(2)*lengths/s(end)));
            end
            layers = cell(numel(lengths) + 1, 1);
            layers{1} = 0;
            for b = 1:numel(lengths)
                layers{b + 1} = s(bends(b)) + lengths(b)*(1:pieces(b))'/pieces(b);
            end
            layers = vertcat(layers{:});
            nL = numel(layers);

            % Every node carries its profile coordinates and its arc length
            Q = [repmat(P, nL, 1) repelem(layers, np, 1)];
            id = reshape(1:np*nL, np, nL);
            lower = id(:, 1:end - 1);
            upper = id(:, 2:end);
            prisms = [reshape(lower(tri(:, 1), :), [], 1) reshape(lower(tri(:, 2), :), [], 1) reshape(lower(tri(:, 3), :), [], 1) ...
                reshape(upper(tri(:, 1), :), [], 1) reshape(upper(tri(:, 2), :), [], 1) reshape(upper(tri(:, 3), :), [], 1)];
            T = phx.internal.Geometry.prismTetrahedra(prisms);

            % Tetrahedra whose corners a zero scale makes coincide, and so
            % have no volume, dropped; a sweep that folds over itself turns
            % some of the rest inside out
            X = onRings(Q, s, spine, scale, U, W);
            [T, flipped] = phx.internal.Geometry.orientTetrahedra(X, T);
            if any(flipped) && ~all(flipped)
                error("phx:Extrusion:folded", ...
                    "The spine bends more sharply than the profile is wide, so the extrusion folds over itself and cannot be filled with tetrahedra. Bend the spine wider or make the profile smaller.");
            end

            % Quadratic: the middles of the edges halfway in the profile
            % coordinates and the arc length, those along the outline of
            % the profile moved onto it, then placed on the rings like the
            % corners. Each tetrahedron is so the image of a straight one in
            % these coordinates, also where a zero scale collapses its
            % corners; the nodes that coincide there are merged after.
            outline = sort(freeBoundary(triangulation(tri, P)), 2);
            corners = size(Q, 1);
            point = mod((1:corners)' - 1, np) + 1;
            [Q, T, ends] = phx.internal.Geometry.quadraticTetrahedra(Q, T);
            side = corners + find(ismember(sort(point(ends), 2), outline, "rows"));
            Q(side, 1:2) = phx.internal.Geometry.closestOnPolyline(profile, Q(side, 1:2));
            V = onRings(Q, s, spine, scale, U, W);
            [V, ~, map] = uniquetol(V, 1e-12, "ByRows", true, "DataScale", max(max(V) - min(V)));
            [used, ~, k] = unique(map(T));
            V = V(used, :);
            T = reshape(k, [], 10);
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
        end
    end

    methods (Access = private)
        function [spine, scale] = meshSpine(obj)
            % The spine and a scale row per point, the points that repeat
            % the one before left out
            spine = obj.Spine;
            scale = obj.Scale;
            if size(scale, 1) ~= size(spine, 1)
                scale = repmat(scale(1, :), size(spine, 1), 1);
            end
            if isempty(spine)
                return
            end
            distinct = [true; vecnorm(diff(spine), 2, 2) > 1e-12*max(max(spine) - min(spine))];
            spine = spine(distinct, :);
            scale = scale(distinct, :);
            if size(spine, 1) < 2
                spine = zeros(0, 3);
                scale = zeros(0, 2);
            end
        end
    end

    methods (Access = {?phx.base.Shape, ?phx.base.Object})
        function eh = createBody(obj, body, primitive)
            ph = phx.internal.PrimitiveHelper(primitive);
            vertices = ph.Vertices';
            switch obj.Envelope
                case "convex"
                    eh = obj.createHullBody(body, vertices);
                case "concave"
                    eh = obj.createTrimeshBody(body, vertices, ph.LinearizedFaces);
            end
        end
    end

end

function X = onRings(Q, s, spine, scale, U, W)
%onRings Points of profile coordinates and arc length [u v s] on the rings of the spine
%   The ring at each spine point is the scaled profile in its frame;
%   between two points the rings are interpolated linearly, as the drawing
%   joins them.
    i = discretize(Q(:, 3), s);
    i(isnan(i)) = numel(s) - 1;
    i = min(i, numel(s) - 1);
    t = (Q(:, 3) - s(i))./(s(i + 1) - s(i));
    ring = @(j) spine(j, :) + Q(:, 1).*scale(j, 1).*U(j, :) + Q(:, 2).*scale(j, 2).*W(j, :);
    X = (1 - t).*ring(i) + t.*ring(i + 1);
end

function mustBeResolution(value)
%mustBeResolution Validates ElementResolution: one or two positive whole numbers
    if ~any(numel(value) == [1 2]) || any(value ~= round(value)) || any(value < 1) || any(~isfinite(value))
        error("phx:Extrusion:badResolution", ...
            "ElementResolution must be a number of cells across the typical thickness of the profile, or that number and the number of layers along the spine (1x2), whole numbers of at least 1.");
    end
end
