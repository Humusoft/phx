classdef Particles < phx.base.ParticleGroup
%phx.Particles Group of sphere particles simulated and drawn in bulk
%
%   Particles is a group of small spheres of one radius and density. They
%   collide with all bodies, and with each other, as bodies do, but the
%   group reads and draws them all at once: one array of positions and one
%   graphics object per redraw instead of a phx.Body each, so that many
%   thousands of them stay fast. Style draws them as points, as spheres of
%   their Radius or as a surface smooth over them.
%
%   phx.Particles(axes, Vertices=P) creates particles at the rows of P
%   (Nx3, in the frame of the group that Position and Orientation place,
%   by default the world frame) and draws them into the given axes
%   object; [] draws nothing.
%
%   phx.Particles(axes, Shape=shape) fills a shape with particles
%   touching each other, on a cubic lattice of their diameter, in the
%   frame of the group:
%
%       grains = phx.Particles(gca, Shape={"Cylinder", "Radius", 0.1, ...
%           "Height", 0.3}, Position=[0 0 0.5], Radius=0.01);
%
%   phx.Particles(___, Name, Value, ...) sets property values according
%   to given name-value pairs.
%
%   See also phx.Body, phx.Simulation, phx.base.ParticleGroup

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters

    properties (Constant, Hidden)
        % Most particles a group may hold, for now: the engine world drops
        % contacts beyond some 10 000 to 15 000 particles touching each other
        MaxCount = 10000
    end

    % Read when the simulation creates the particles
    properties
        % Radius of every particle (m)
        Radius (1, 1) double {mustBePositive, mustBeFinite} = 0.02

        % Density of the particles (kg/m^3)
        Density (1, 1) double {mustBePositive, mustBeFinite} = 1000

        % Rotation of the particles: false = they only slide, true = they also
        % rotate and roll
        Rotation (1, 1) logical = false
    end

    % Settings that apply at any time
    properties
        % Damping of the angular velocities (1/s) of rotating particles
        AngularDamping (1, 1) double {mustBeNonnegative} = 0

        % Collisions of the particles with each other
        SelfCollisions (1, 1) logical = true

        % Sleeping of particles at rest: a resting heap then costs next to
        % nothing until a body or a force touches it
        Sleeping (1, 1) logical = false

        % How the particles are drawn: "points", each particle a point of
        % MarkerSize; "spheres", each particle a sphere of its Radius, of
        % 80 triangles (the slowest to draw, some 10 ms per redraw for 3000
        % particles); or "surface", a surface smooth over them, less so
        % than that of phx.Liquid (each redraw computes it, some 8 ms for
        % 3000 particles), for many small grains whose heap matters more
        % than each grain; a lone particle shows only as a speck. Points keep their
        % size on the screen as the view zooms, spheres and the surface
        % their size in the scene.
        Style {mustBeMember(Style, ["points", "spheres", "surface"])} = "points"
    end

    properties (Access = private)
        % The surface and the spheres: TriangleStrips in the Viewer,
        % patches elsewhere
        hS
        hB
        Strip = false

        % The sphere drawn at each particle: unit vertices (3xK) and
        % triangles (3xM); the triangles, normals and the count of spheres
        % they are made for
        SphereVertices
        SphereFaces
        SphereIndices
        SphereNormals
        SphereCount = 0
    end

    % Views of Density, read when the simulation creates the particles.
    % Given to the constructor, they are taken after Vertices and Radius
    % and override a Density given there.
    properties (Dependent)
        % Mass of one particle (kg); setting it sets the Density for the
        % present Radius
        ParticleMass (1, 1) double {mustBePositive, mustBeFinite}

        % Total mass of the particles (kg), Count times ParticleMass;
        % setting it sets the Density for the present Count and Radius,
        % so particles added or removed later change it
        Mass (1, 1) double {mustBePositive, mustBeFinite}
    end

    methods
        function obj = Particles(ParentAxes, Options)
            arguments
                ParentAxes = gca
                Options.?phx.Particles
            end

            % Set default values
            obj.SimulationOrder = "none";
            obj.RedrawOrder = "after";
            obj.Color = phx.base.Shape.newColor;

            % Process input arguments; a Shape is filled once they are all
            % set, and the velocities and the views of Density need the
            % particles (and their Radius), so they come last
            obj.ParentAxes = ParentAxes;
            obj.checkSources(Options);
            late = intersect(["Velocities" "ParticleMass" "Mass"], string(fieldnames(Options))', "stable");
            obj.Deferred = true;
            phx.internal.applyArguments(rmfield(Options, late), obj);
            obj.Deferred = false;
            obj.refill;
            for name = late
                obj.(name) = Options.(name);
            end

            obj.createMarker;
            obj.createSurface;
            obj.createSpheres;
            obj.applyStyle;
        end

        function set.Style(obj, value)
            obj.Style = string(value);
            obj.applyStyle;
        end

        function set.Radius(obj, value)
            obj.Radius = value;
            obj.refill;
        end

        function value = get.ParticleMass(obj)
            value = obj.Density*4/3*pi*obj.Radius^3;
        end

        function set.ParticleMass(obj, value)
            obj.Density = value/(4/3*pi*obj.Radius^3);
        end

        function value = get.Mass(obj)
            value = obj.Count*obj.ParticleMass;
        end

        function set.Mass(obj, value)
            n = obj.Count;
            if n == 0
                error("phx:Particles:noParticles", "Mass needs the particles: give their Vertices or a Shape first.");
            end
            obj.ParticleMass = value/n;
        end

        function set.AngularDamping(obj, value)
            obj.AngularDamping = value;
            obj.engineSet('angulardamping', value);
        end

        function set.SelfCollisions(obj, value)
            obj.SelfCollisions = value;
            obj.engineSet('selfcollisions', value);
        end

        function set.Sleeping(obj, value)
            obj.Sleeping = value;
            obj.engineSet('sleeping', value);
        end
    end

    methods (Access = protected)
        function handle = createGroup(obj, world)
            handle = phxEngine('add', world, 'particles', obj.worldPoints, ...
                obj.Radius, obj.ParticleMass, obj.Rotation);
            phxEngine('set', world, handle, 'angulardamping', obj.AngularDamping);
            phxEngine('set', world, handle, 'selfcollisions', obj.SelfCollisions);
            phxEngine('set', world, handle, 'sleeping', obj.Sleeping);
        end

        function r = particleRadius(obj)
            r = obj.Radius;
        end

        function d = fillSpacing(obj)
            % A Shape is filled with particles touching each other
            d = 2*obj.Radius;
        end

        function checkCount(~, n)
            if n > phx.Particles.MaxCount
                error("phx:Particles:tooMany", "A particle group holds at most %d particles for now; %d were given.", ...
                    phx.Particles.MaxCount, n);
            end
        end

        function redraw(obj)
            % The particles drawn outside the simulation steps, as points,
            % as spheres or as the surface over them
            redraw@phx.base.ParticleGroup(obj);
            if obj.Style == "surface" && ~isempty(obj.hS) && isvalid(obj.hS)
                obj.drawSurface(obj.CurrentVertices');
            elseif obj.Style == "spheres" && ~isempty(obj.hB) && isvalid(obj.hB)
                obj.drawSpheres(obj.CurrentVertices');
            end
        end

        function applyTint(obj)
            % The shades of the points, and of the spheres when they are
            % drawn
            applyTint@phx.base.ParticleGroup(obj);
            obj.tintSpheres;
        end
    end

    methods (Access = private)
        function createSurface(obj)
            % In the Viewer a TriangleStrip, which redraws faster than a
            % patch; matte, as dry grains are (phx.base.Object recolors
            % both with Color later)
            color = obj.Color;
            parent = obj.Graphics.Parent;
            obj.Strip = ~isempty(parent) && isappdata(parent, "phxAxes");
            if obj.Strip
                obj.hS = matlab.graphics.primitive.world.TriangleStrip("Parent", obj.Graphics, ...
                    "ColorData", uint8([color 1]*255)', ...
                    "ColorBinding", "object", "NormalBinding", "interpolated", "HitTest", "on", ...
                    "AmbientStrength", 0.35, "DiffuseStrength", 0.8, "SpecularStrength", 0.05, ...
                    "SpecularExponent", 5, "SpecularColorReflectance", 1);
            else
                obj.hS = patch(obj.Graphics, "Faces", zeros(0, 3), "Vertices", zeros(0, 3), ...
                    "FaceColor", color, ...
                    "EdgeColor", "none", "FaceLighting", "gouraud", "SpecularStrength", 0.05, ...
                    "SpecularExponent", 5, "BackFaceLighting", "reverselit");
            end
        end

        function createSpheres(obj)
            % A sphere of 80 triangles at each particle, the vertices of
            % all of them in one primitive (phx.base.Object recolors it
            % with Color later, keeping the shades of RandomTint)
            [V, ~, F] = phx.internal.Geometry.icosphere(2);
            [V, ~, weld] = unique(round(V, 12), "rows", "stable");
            obj.SphereVertices = V';
            obj.SphereFaces = weld(F(:, [1 3 2]))';    % turned outwards
            color = obj.Color;
            if obj.Strip
                obj.hB = matlab.graphics.primitive.world.TriangleStrip("Parent", obj.Graphics, ...
                    "ColorData", uint8([color 1]*255)', ...
                    "ColorBinding", "object", "NormalBinding", "interpolated", "HitTest", "on", ...
                    "AmbientStrength", 0.35, "DiffuseStrength", 0.8, "SpecularStrength", 0.15, ...
                    "SpecularExponent", 10, "SpecularColorReflectance", 1);
            else
                obj.hB = patch(obj.Graphics, "Faces", zeros(0, 3), "Vertices", zeros(0, 3), ...
                    "FaceColor", color, ...
                    "EdgeColor", "none", "FaceLighting", "gouraud", "SpecularStrength", 0.15, ...
                    "SpecularExponent", 10);
            end
        end

        function applyStyle(obj)
            % The marker, the spheres or the surface shown, the others
            % hidden and empty
            if isempty(obj.hB) || ~isvalid(obj.hB)
                return
            end
            obj.hM.Visible = obj.Style == "points";
            obj.hS.Visible = obj.Style == "surface";
            obj.hB.Visible = obj.Style == "spheres";
            if obj.Style ~= "surface"
                obj.drawSurface(zeros(3, 0));
            end
            if obj.Style ~= "spheres"
                obj.drawSpheres(zeros(3, 0));
            end
            obj.redraw;
        end

        function drawSpheres(obj, P)
            % The spheres at the particles at P (3xN); their triangles,
            % normals and shades are made again when the count changes
            n = size(P, 2);
            K = size(obj.SphereVertices, 2);
            V = reshape(permute(P, [1 3 2]) + obj.Radius*obj.SphereVertices, 3, []);
            rebuild = n ~= obj.SphereCount;
            if rebuild
                obj.SphereCount = n;
                obj.SphereIndices = uint32(reshape(obj.SphereFaces(:) + K*(0:n - 1), 1, []));
                obj.SphereNormals = single(repmat(obj.SphereVertices, 1, n));
            end
            if obj.Strip
                % Only the vertices change from one redraw to the next: the
                % normals and triangles are sent with a new count only
                hB = obj.hB;
                hB.VertexData = single(V);
                if rebuild
                    hB.NormalData = obj.SphereNormals;
                    hB.VertexIndices = obj.SphereIndices;
                end
            else
                set(obj.hB, "Faces", double(reshape(obj.SphereIndices, 3, [])'), "Vertices", V', ...
                    "VertexNormals", double(obj.SphereNormals'));
            end
            if rebuild
                % The shades of the new count, once the vertices are there
                if numel(obj.Shades) ~= n && n > 0
                    obj.fitShades(n);     % tints the spheres too
                else
                    obj.tintSpheres;
                end
            end
        end

        function tintSpheres(obj)
            % Each sphere in the shade of its particle, or all in Color
            hB = obj.hB;
            if isempty(hB) || ~isvalid(hB)
                return
            end
            color = obj.Color;   % read from the primitives: before their shades go
            n = obj.SphereCount;
            shaded = obj.RandomTint > 0 && n > 0 && numel(obj.Shades) == n;
            if shaded
                K = size(obj.SphereVertices, 2);
                setappdata(hB, 'phxPointShade', repelem(1 - obj.Shades*obj.RandomTint, 1, K));
            else
                for key = ["phxPointShade", "phxBaseColor"]
                    if isappdata(hB, key)
                        rmappdata(hB, key);
                    end
                end
            end
            if obj.Strip
                hB.ColorBinding = phx.internal.choose({'object', 'interpolated'}, shaded + 1);
            end
            ph = phx.internal.PrimitiveHelper(hB);
            ph.Color = color;
        end

        function drawSurface(obj, P)
            % The surface over the particles at P (3xN): that of a liquid
            % whose spacing is the diameter of the particles, smoothed less
            % (0.45 of it, a liquid 0.6), so that the grains show
            [V, F, N] = phx.internal.computeLiquidSurface(P, 2*obj.Radius, 0.45);
            if obj.Strip
                hS = obj.hS;
                hS.VertexData = V;
                hS.NormalData = N;
                hS.VertexIndices = reshape(F, 1, []);
            else
                set(obj.hS, "Faces", double(F'), "Vertices", double(V'), "VertexNormals", double(N'));
            end
        end
    end

    methods (Static, Access = protected)
        function updateView(cellObjs, dt, time, world) %#ok<INUSD>
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};
                P = phxEngine('get', world, obj.ObjectHandle, 'positions');
                if obj.Style == "surface"
                    obj.drawSurface(P);
                elseif obj.Style == "spheres"
                    obj.drawSpheres(P);
                else
                    obj.hM.VertexData = single(P);
                end
            end
        end
    end

end
