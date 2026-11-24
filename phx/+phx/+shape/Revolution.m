classdef Revolution < phx.base.Shape
%phx.shape.Revolution Profile revolved about an axis
%
%   Visual appearance is based on a geometry of revolved profile defined by
%   the user.
%
%   Collision shape is selected by the Envelope property: the convex hull of
%   the revolved mesh, the exact concave triangle mesh, a bounding cylinder
%   about the revolution axis, or the profile revolved exactly as a stack of
%   truncated cones, one per profile segment. The cones are round about the
%   axis, so a body rolls on them smoothly where a faceted hull or mesh
%   would not; they need a profile with one radius per height (no bore, no
%   overhang). The volume and its moments (the mass properties at
%   the density of the body) are always calculated from the actual
%   triangular mesh, an open profile closed to the axis first (see Profile).
%   A hollow body takes a profile that returns to its first point, giving
%   the wall a thickness, and Envelope "concave".
%
%   As the Shape of a phx.FlexibleBody, the solid is filled with a mesh of
%   tetrahedra (generateVolumetricMesh): its section meshed with triangles
%   and revolved in sectors; as the Shape of a phx.SoftBody, it is covered
%   with a mesh of evenly spaced vertices (generateSurfaceMesh). The
%   ElementResolution sets how fine they are.
%
%   phx.shape.Revolution() creates a shape with default parameters.
%
%   phx.shape.Revolution(Name, Value, ...) creates a shape and sets properties
%   values according to given name-value pairs.
%
%   See also phx.Body, phx.FlexibleBody, phx.SoftBody, phx.shape.Extrusion

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties
        % Revolution profile along modeling axis
        % Matrix Mx2 where each row is one point of the generatrix as
        % [axis radius]. The curve is reversed automatically when it runs the
        % way that would turn the solid inside out. A generatrix ending on the
        % axis closes the body by revolving; one that returns to its first
        % point (a loop that leaves the axis) makes a hollow body, such as a
        % pipe or a cup. An end left off the axis is drawn open, but the mass
        % is that of the solid closed there by a disc square to the axis.
        Profile (:, 2) double

        % Modeling axis of the revolution
        Axis {mustBeMember(Axis, ["x", "y", "z"])} = "z"

        % Number of revolution segments
        Segments (1, 1) double = 45

        % Collision envelope: "convex" hull, "concave" triangle mesh,
        % bounding "cylinder" about the revolution axis, or "cones": the
        % profile revolved exactly, one truncated cone per segment, which
        % needs the axial coordinates of the profile not to turn back
        Envelope {mustBeMember(Envelope, ["convex", "concave", "cylinder", "cones"])} = "convex"

        % Resolution of the meshes of flexible and soft bodies: the number
        % of cells across the typical thickness of the section the profile
        % bounds (the median of its thickness, the section of a solid taken
        % whole, across the axis), with as many sectors around the axis as
        % make the cells about square at the largest radius; or that number
        % and the number of sectors (1x2). A thin wall makes the cells
        % small, so a hollow body is best given its sectors.
        ElementResolution (1, :) double {mustBeResolution} = 2
    end

    methods
        function obj = Revolution(Options)
            arguments
                Options.?phx.shape.Revolution
            end

            % Process input arguments
            obj = phx.internal.applyArguments(Options, obj);
            if isnan(obj.Color(1))
                obj.Color = phx.base.Shape.newColor;
            end
            if obj.Envelope == "cones"
                phx.shape.Revolution.conesProfile(obj.Profile);
            end
        end

        function obj = set.Profile(obj, value)
            % The vertex normals and the triangle winding both follow the
            % direction the generatrix runs in - and, unlike the extrusion,
            % they already agree - so a generatrix drawn the other way comes
            % out inside out in the picture and in the collision mesh alike.
            % Close it through the axis and require the enclosed area to be
            % negative; for a generatrix that is already a closed loop the two
            % points added on the axis coincide and contribute nothing, so the
            % one test covers both kinds.
            if size(value, 1) > 1
                g = [value; value(end, 1) 0; value(1, 1) 0];
                if sum(g(1:end - 1, 1).*g(2:end, 2) - g(2:end, 1).*g(1:end - 1, 2)) > 0
                    value = flipud(value);
                end
            end
            obj.Profile = value;
        end

        function drawTo(obj, target)
            [V, N, F, T] = phx.internal.Geometry.revolution((obj.Profile), obj.Segments, false, false);
            [V, N] = phx.internal.Geometry.switchZAxis(obj.Axis, V, N);
            
            primitive = obj.drawMesh(target, V, N, F, T, obj.getTexture);
            setappdata(primitive, "phxShape", obj);
        end

        function [volume, inertia, center] = computeVolume(obj)
            % Integrate the solid the profile bounds; see solidProfile
            [V, ~, F] = phx.internal.Geometry.revolution(obj.solidProfile, obj.Segments, false, false);
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);

            [volume, ~, Icm, center] = phx.internal.Geometry.meshMass(V, F, 1);
            inertia = Icm([1 5 9]);
        end

        function [V, T] = generateVolumetricMesh(obj)
        %generateVolumetricMesh Returns a mesh of tetrahedra that fills the solid.
        %
        %   [V, T] = generateVolumetricMesh(revolution) returns a mesh of
        %   tetrahedra that fills the solid of revolution, as
        %   phx.FlexibleBody takes it: its vertices V (Mx3, in the shape
        %   frame) and its quadratic tetrahedra T (Kx10 vertex indices: the
        %   corners, of positive volume, then the vertices in the middles of
        %   the edges 12 23 13 14 24 34). The section the profile bounds
        %   (closed as for the mass, see Profile) is filled with triangles
        %   as ElementResolution sets, its corners kept; each triangle swept
        %   over a sector is split into three tetrahedra, and the points on
        %   the axis are shared by all sectors. The vertices in the middles
        %   of the edges on the surface are moved onto it.
        %
        %   See also phx.FlexibleBody, phx.shape.Revolution.ElementResolution

            [loop, segments, h, sectors] = obj.meshSection;
            [P, tri] = phx.internal.Geometry.polygonTriangles(loop, h);
            [V, T] = phx.internal.Geometry.revolvedTetrahedra(P, tri, sectors);

            % The middles of the edges on the surface moved onto it: to the
            % closest point of the profile in their meridian plane
            F = sort([T(:, [1 2 3]); T(:, [1 2 4]); T(:, [1 3 4]); T(:, [2 3 4])], 2);
            [faces, ~, k] = unique(F, "rows");
            outer = faces(accumarray(k, 1) == 1, :);
            surface = unique(sort([outer(:, [1 2]); outer(:, [2 3]); outer(:, [1 3])], 2), "rows");
            corners = size(V, 1);
            [V, T, ends] = phx.internal.Geometry.quadraticTetrahedra(V, T);
            on = corners + find(ismember(ends, surface, "rows"));
            rho = sqrt(sum(V(on, 1:2).^2, 2));
            [r, z] = closestOnSegments(segments, rho, V(on, 3));
            V(on, :) = [V(on, 1:2).*r./max(rho, realmin) z];
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
        end

        function [V, F] = generateSurfaceMesh(obj)
        %generateSurfaceMesh Returns a triangle mesh of the surface of the solid.
        %
        %   [V, F] = generateSurfaceMesh(revolution) returns a triangle mesh
        %   of the surface of the solid of revolution, as phx.SoftBody takes
        %   it: its vertices V (Nx3, in the shape frame) and its triangles F
        %   (Mx3 vertex indices, counter-clockwise seen from outside). The
        %   profile (closed as for the mass, see Profile) is cut into pieces
        %   as ElementResolution sets, its corners kept, and each point
        %   becomes a ring of vertices, with as many as its circumference
        %   takes, so that the vertices are spaced about evenly.
        %
        %   See also phx.SoftBody, phx.shape.Revolution.ElementResolution,
        %   phx.shape.Revolution.generateVolumetricMesh

            [loop, ~, h, sectors, closed] = obj.meshSection;
            around = 2*pi*max(loop(:, 1))/sectors;
            [points, corner] = phx.internal.Geometry.resampledPolyline(loop, h, closed);

            % Points too near the axis for a ring of three vertices left
            % out, but for the corners, so that the vertices do not crowd
            % towards it
            points = points(corner | round(2*pi*points(:, 1)/around) >= 3, :);
            if closed
                points(end + 1, :) = points(1, :);
            end
            [V, F] = phx.internal.Geometry.ringSurface(points, [Inf around]);
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
        end
    end

    methods (Access = private)
        function profile = solidProfile(obj)
            % The profile closed into the boundary of a solid. A loop (last
            % point back on the first) bounds one already, hollow or not, and
            % so does a profile with both ends on the axis. An end off the
            % axis would leave a hole in the revolved surface, which then
            % bounds no volume (the mass came out as a fraction of the body
            % that depended on where the origin lay); it is closed by a disc
            % square to the axis, giving the solid the "convex", "cones" and
            % "cylinder" envelopes collide with.
            profile = obj.Profile;
            if size(profile, 1) < 2 || isequal(profile(1, :), profile(end, :))
                return
            end
            if profile(1, 2) ~= 0
                profile = [profile(1, 1) 0; profile];
            end
            if profile(end, 2) ~= 0
                profile = [profile; profile(end, 1) 0];
            end
        end

        function [loop, segments, h, sectors, closed] = meshSection(obj)
            % The section that the meshes of flexible and soft bodies take,
            % as [r z] points counter-clockwise: the polygon to fill (loop,
            % closed implicitly, along the axis for a solid), the segments
            % of the surface [r1 z1 r2 z2], the size h of the cells and the
            % number of sectors about the axis, as the ElementResolution
            % sets them, and whether the profile is a closed loop. The
            % ElementResolution counts the cells across the thickness of
            % the whole section, a solid one taken across the axis.
            profile = obj.solidProfile;
            rz = profile(:, [2 1]);
            if sum(rz(1:end - 1, 1).*rz(2:end, 2) - rz(2:end, 1).*rz(1:end - 1, 2)) < 0
                rz = flipud(rz);    % Profile is reversed to run this way already
            end
            area = 0;
            closed = false;
            if size(rz, 1) > 2
                closed = isequal(rz(1, :), rz(end, :));
                if closed
                    loop = rz(1:end - 1, :);
                    section = loop;
                else
                    loop = rz;
                    section = [rz; flipud(rz(2:end - 1, :)).*[-1 1]];
                end
                area = polyarea(loop(:, 1), loop(:, 2));
            end
            if ~(area > 0)
                error("phx:Revolution:noSection", ...
                    "The profile bounds no section to fill with tetrahedra: give it at least three points that enclose an area with the axis or among themselves.");
            end
            segments = [rz(1:end - 1, :) rz(2:end, :)];

            n = obj.ElementResolution;
            h = phx.internal.Geometry.sectionThickness(section)/n(1);
            if isscalar(n)
                n(2) = max(3, round(2*pi*max(loop(:, 1))/h));
            end
            sectors = n(2);
        end
    end

    methods (Access = {?phx.base.Shape, ?phx.base.Object})
        function eh = createBody(obj, body, primitive)
            switch obj.Envelope
                case "cylinder"
                    % Bounding cylinder (centered on the shape origin)
                    ext = max(abs(obj.Profile), [], 1);
                    eh = phxEngine('add', body.WorldHandle, 'cylinder', body.TypeID, ext(2), 2*ext(1), char(obj.Axis), body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
                case "cones"
                    % The profile revolved exactly (no graphics needed)
                    profile = phx.shape.Revolution.conesProfile(obj.Profile);
                    eh = phxEngine('add', body.WorldHandle, 'revolution', body.TypeID, profile, char(obj.Axis), body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
                case "convex"
                    ph = phx.internal.PrimitiveHelper(primitive);
                    vertices = ph.Vertices';
                    eh = obj.createHullBody(body, vertices);
                case "concave"
                    ph = phx.internal.PrimitiveHelper(primitive);
                    vertices = ph.Vertices';
                    eh = obj.createTrimeshBody(body, vertices, ph.LinearizedFaces);
            end
        end
    end

    methods (Static, Access = private)
        function profile = conesProfile(profile)
            % The profile as the engine's cones take it, [axial; radial] with
            % the axial coordinates not decreasing. Points at either end that
            % run along the axis enclose nothing and go (a closed profile
            % returns that way); a profile that turns back anywhere else
            % cannot be built from cones.
            off = find(profile(:, 2) ~= 0);
            if ~isempty(off)
                profile = profile(max(off(1) - 1, 1):min(off(end) + 1, end), :);
            end
            if size(profile, 1) < 2
                profile = profile';
                return
            end
            if profile(end, 1) < profile(1, 1)
                profile = flipud(profile);
            end
            tolerance = 1e-6*max([abs(profile(:, 1) - profile(1, 1)); profile(:, 2)]);
            if any(diff(profile(:, 1)) < -tolerance)
                error("phx:Revolution:profileNotMonotonic", ...
                    "Envelope ""cones"" needs a profile with one radius per height: its axial " + ...
                    "coordinates must not turn back. Use Envelope ""concave"" or ""convex"" for this profile.");
            end
            profile = profile';
        end
    end

end

function [r, z] = closestOnSegments(segments, rho, height)
%closestOnSegments Closest points [r z] of segments [r1 z1 r2 z2] to the points [rho height]
    best = inf(size(rho));
    r = rho;
    z = height;
    for k = 1:size(segments, 1)
        a = segments(k, 1:2);
        e = segments(k, 3:4) - a;
        if ~any(e)
            continue
        end
        t = max(0, min(1, ((rho - a(1))*e(1) + (height - a(2))*e(2))/sum(e.^2)));
        pr = a(1) + t*e(1);
        pz = a(2) + t*e(2);
        d = (rho - pr).^2 + (height - pz).^2;
        closer = d < best;
        best(closer) = d(closer);
        r(closer) = pr(closer);
        z(closer) = pz(closer);
    end
end

function mustBeResolution(value)
%mustBeResolution Validates ElementResolution: one or two positive whole numbers
    if ~any(numel(value) == [1 2]) || any(value ~= round(value)) || any(value < 1) ...
            || any(~isfinite(value)) || (numel(value) == 2 && value(2) < 3)
        error("phx:Revolution:badResolution", ...
            "ElementResolution must be a number of cells across the typical thickness of the section, or that number and the number of sectors around the axis (1x2), whole numbers of at least 1 and at least 3 sectors.");
    end
end