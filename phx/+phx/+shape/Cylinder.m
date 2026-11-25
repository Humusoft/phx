classdef Cylinder < phx.base.Shape
%phx.shape.Cylinder Cylinder shape
%
%   Visual appearance is based on a revolved profile with an adjustable
%   level of detail (Segments).
%
%   Collision shape and mass properties are modeled as an ideal cylinder
%   independent of the visual details.
%
%   As the Shape of a phx.FlexibleBody, the cylinder is filled with a mesh
%   of tetrahedra (generateVolumetricMesh); as the Shape of a phx.SoftBody,
%   it is covered with rings of evenly spaced vertices
%   (generateSurfaceMesh). The ElementResolution sets how fine they are.
%
%   phx.shape.Cylinder() creates a shape with default parameters.
%
%   phx.shape.Cylinder(Name, Value, ...) creates a shape and sets property
%   values according to the given name-value pairs.
%
%   See also phx.Body, phx.FlexibleBody, phx.SoftBody, phx.shape.Cone

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> interface methods keep their full argument lists

    properties
        % Cylinder diameter
        Diameter (1, 1) double = 1

        % Cylinder height
        Height (1, 1) double = 1

        % Modeling axis of the cylinder
        Axis {mustBeMember(Axis, ["x", "y", "z"])} = "z"

        % Number of segments around the axis
        Segments (1, 1) double = 24

        % Resolution of the meshes of flexible and soft bodies: the number
        % of cells across the smaller of the diameter and the height, the
        % other one cut into cells as close to cubes as possible, or the
        % numbers of cells across the diameter and along the height (1x2)
        ElementResolution (1, :) double {mustBeResolution} = 2
    end

    properties (Dependent)
        % Cylinder radius
        Radius (1, 1) double
    end

    methods
        function obj = Cylinder(Options)
            arguments
                Options.?phx.shape.Cylinder
            end

            % Process input arguments
            obj = phx.internal.applyArguments(Options, obj);
            if isnan(obj.Color(1))
                obj.Color = phx.base.Shape.newColor;
            end
        end

        function obj = set.Radius (obj, radius)
            obj.Diameter = radius*2;
        end

        function radius = get.Radius (obj)
            radius = obj.Diameter/2;
        end

        function drawTo(obj, target)
            [V, N, F, T] = phx.internal.Geometry.revolution([-0.5 0.5; 0.5 0.5], obj.Segments, true, true);
            V = V.*[obj.Diameter obj.Diameter obj.Height];
            [V, N] = phx.internal.Geometry.switchZAxis(obj.Axis, V, N);
            
            primitive = obj.drawMesh(target, V, N, F, T, obj.getTexture);
            setappdata(primitive, "phxShape", obj);
        end

        function [volume, inertia, center] = computeVolume(obj)
            rq = (obj.Diameter/2)^2;
            h = obj.Height;
            volume = pi*rq*h;
            ia = volume*rq/2;
            io = volume*(h^2 + 3*rq)/12;
            inertia = phx.internal.Geometry.switchZAxis(obj.Axis, [io io ia]);
            center = [0 0 0];
        end

        function [V, T] = generateVolumetricMesh(obj)
        %generateVolumetricMesh Returns a mesh of tetrahedra that fills the cylinder.
        %
        %   [V, T] = generateVolumetricMesh(cylinder) returns a mesh of
        %   tetrahedra that fills the cylinder, as phx.FlexibleBody takes
        %   it: its vertices V (Nx3, in the shape frame) and its quadratic
        %   tetrahedra T (Kx10 vertex indices: the corners, of positive
        %   volume, then the vertices in the middles of the edges 12 23 13
        %   14 24 34). Its cross-section is a square core surrounded by four
        %   blocks of cells reaching the circle, stacked in layers along the
        %   axis, with about as many cells across the diameter and along
        %   the height as ElementResolution sets; each cell is split into
        %   six tetrahedra. The vertices in the middles of the edges on the
        %   curved surface are moved onto it, so that the curved tetrahedra
        %   follow it even when they are coarse.
        %
        %   See also phx.FlexibleBody, phx.shape.Cylinder.ElementResolution,
        %   phx.shape.Cylinder.generateSurfaceMesh

            r = obj.Diameter/2;
            h = obj.Height;
            n = obj.ElementResolution;
            if isscalar(n)
                n = max(1, round([2*r h]*n/min(2*r, h)));
            end

            [nc, m, a] = phx.internal.Geometry.cubedDivisions(n(1));
            [V, T] = phx.internal.Geometry.cubedCylinder(nc, m, n(2), a);
            V = V.*[r r h];

            % The edges on the surface with both ends on the curved side
            % have their middles moved radially onto it
            onSide = abs(sqrt(sum(V(:, 1:2).^2, 2)) - r) < 1e-12*r;
            [V, T, on] = phx.internal.Geometry.quadraticSurface(V, T, onSide);
            V(on, 1:2) = r*V(on, 1:2)./sqrt(sum(V(on, 1:2).^2, 2));
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
        end

        function [V, F] = generateSurfaceMesh(obj)
        %generateSurfaceMesh Returns a triangle mesh of the surface of the cylinder.
        %
        %   [V, F] = generateSurfaceMesh(cylinder) returns a triangle mesh of
        %   the surface of the cylinder, as phx.SoftBody takes it: its
        %   vertices V (Nx3, in the shape frame) and its triangles F (Mx3
        %   vertex indices, counter-clockwise seen from outside). The side
        %   and the ends are covered by rings of vertices, each with as many
        %   as its circumference takes, so that the vertices are spaced
        %   about evenly as ElementResolution sets and a soft body spreads
        %   its mass evenly over the surface.
        %
        %   See also phx.SoftBody, phx.shape.Cylinder.ElementResolution,
        %   phx.shape.Cylinder.generateVolumetricMesh

            r = obj.Diameter/2;
            h = obj.Height;
            n = obj.ElementResolution;
            if isscalar(n)
                spacing = min(2*r, h)/n;
            else
                spacing = [h/n(2) 2*r/n(1)];
            end
            profile = [0 -h/2; r -h/2; r h/2; 0 h/2];
            [V, F] = phx.internal.Geometry.ringSurface(profile, spacing);
            V = phx.internal.Geometry.switchZAxis(obj.Axis, V);
        end
    end

    methods (Access = {?phx.base.Shape, ?phx.base.Object})
        function eh = createBody(obj, body, primitive)
            eh = phxEngine('add', body.WorldHandle, 'cylinder', body.TypeID, obj.Diameter/2, obj.Height, char(obj.Axis), body.Transform, body.Mass, body.Inertia, body.CenterOfMass);
        end
    end

end

function mustBeResolution(value)
%mustBeResolution Validates ElementResolution: one or two positive whole numbers
    if ~any(numel(value) == [1 2]) || any(value ~= round(value)) || any(value < 1) || any(~isfinite(value))
        error("phx:Cylinder:badResolution", ...
            "ElementResolution must be a number of cells across the smaller of the diameter and the height, or the numbers of cells across the diameter and along the height (1x2), whole numbers of at least 1.");
    end
end