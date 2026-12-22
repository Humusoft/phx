classdef Zone < phx.base.Object
%phx.Zone Spatial zone detecting bodies inside a region
%
%   Zone monitors which bodies are located inside a box-shaped region of
%   space and reports them during the simulation. The zone is anchored to a
%   parent body and defined relative to it, so a zone attached to a moving
%   body moves along with it.
%
%   The current occupants are available as an array of phx.Body objects
%   (Contents) and their number (Count). The total mass of the dynamic
%   occupants and their common center of mass are available as Mass and
%   CenterOfMass. Cumulative throughput is available as EnteredCount /
%   ExitedCount. Optional EnteredFcn / ExitedFcn callbacks fire the moment
%   a body enters or leaves the region.
%
%   z = phx.Zone(body) creates a unit-cube zone centered on the origin of
%   the given anchor body.
%
%   z = phx.Zone(___, name, value, ...) creates a zone and sets property
%   values according to the given name-value pairs.
%
%   See also phx.Measure, phx.Trace, phx.Logger

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private, Transient)
        % Bodies actually tested each step (resolved watch set). Cached at
        % initObject (active zone) or at the first update() after a rebuild
        % (passive zone); only changes on a pipeline rebuild.
        Watched = phx.Body.empty

        % Engine handles of Watched, for reading their positions in one
        % call. Collected at the first stepped tick after a rebuild, when
        % the bodies have their engine counterparts; left empty when some
        % watched body has none (it is outside the simulation)
        WatchedHandles = zeros(1, 0, 'uint64')
        HandlesCollected = false

        % Membership mask over Watched (1-by-N logical) from the previous
        % step. Serves as the "prev" set for the enter/exit diff.
        Mask = false(1, 0)

        % Scene-changed flag for passive zones. Set on every pipeline rebuild;
        % consumed (triggering a watch-set rebuild) by the next update().
        Dirty = true

        % Graphics primitives of the region box: translucent faces and edges
        hFaces
        hEdges
    end

    properties (Dependent, SetAccess = private)
        % Array of phx.Body objects currently inside the zone
        Contents

        % Number of bodies currently inside the zone
        Count

        % Total mass (kg) of the dynamic bodies currently inside the zone
        Mass

        % Common center of mass [x y z] of the dynamic bodies currently
        % inside the zone, in world coordinates; NaN when there are none
        CenterOfMass
    end

    properties (SetAccess = private)
        % Cumulative number of enter events since the last pipeline rebuild
        EnteredCount (1, 1) double = 0

        % Cumulative number of exit events since the last pipeline rebuild
        ExitedCount (1, 1) double = 0
    end

    properties
        % Full box dimensions [x y z] in the local frame of the zone
        Size (1, 3) double = [1 1 1]

        % Center offset in the local frame of the anchor body
        Position (1, 3) double = [0 0 0]

        % Zone orientation (Euler angles) relative to the anchor body,
        % following the phx.Body.EulerAngles convention
        EulerAngles (1, 3) double = [0 0 0]

        % Bodies to watch. Empty (default) watches every body of the
        % simulation except the anchor; static bodies are skipped when the
        % anchor is static too.
        Bodies (1, :) = phx.Body.empty

        % Callback fired as EnteredFcn(zone, body) when a body enters
        EnteredFcn = []

        % Callback fired as ExitedFcn(zone, body) when a body leaves
        ExitedFcn = []
    end

    methods
        function obj = Zone(Parent, Options)
            arguments
                Parent (1, 1) {mustBeA(Parent, "phx.Body")}
                Options.?phx.Zone
            end

            % Set default values
            obj.SimulationOrder = "after";  % run after the solve: Matrix cache is fresh
            obj.RedrawOrder = "after";
            obj.ParentAxes = Parent.ParentAxes;
            obj.Color = [0 0.6 1];

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild(Parent, obj);
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon(Parent);
                rethrow(err);
            end

            % Create graphics objects (unit cube, scaled via the hgtransform)
            obj.buildBox;
        end

        function c = get.Contents(obj)
            c = obj.Watched(obj.Mask);
        end

        function n = get.Count(obj)
            n = nnz(obj.Mask);
        end

        function m = get.Mass(obj)
            m = sum(obj.massPoints);
        end

        function p = get.CenterOfMass(obj)
            [m, P] = obj.massPoints;
            M = sum(m);
            if M > 0
                p = (P*m')'/M;
            else
                p = [NaN NaN NaN];
            end
        end

        function update(objs)
        %update Recompute occupancy now and fire any enter/exit callbacks.
        %
        %   update(zone) forces a detection tick immediately, outside the
        %   simulation step. Use it to read Count / Contents from a passive
        %   zone (one created with SimulationOrder = "none"), which is not
        %   evaluated during stepping and therefore costs nothing per substep.
        %
        % See also phx.Zone.Count, phx.Zone.Contents

            for obj = objs
                if obj.Dirty                % re-enumerate only after a change
                    obj.resolveWatched;
                    obj.Dirty = false;
                end
                obj.detect;
            end
        end
    end

    methods (Access = private)
        function resolveWatched(obj)
            % (Re)build the watch set from the current scene and reset the
            % detection state (mask + counters). Static scenery is skipped
            % ONLY when the zone's own anchor is static too - if the anchor
            % moves, "static" bodies move relative to the zone and must stay
            % detectable. Vectorized so rebuild-heavy scenes stay cheap.
            if isempty(obj.Bodies)
                sim = obj.getParentSim;
                if isempty(sim)
                    bs = phx.Body.empty;
                else
                    ch = sim.Children;
                    bs = [ch{cellfun(@(b) isa(b, 'phx.Body'), ch)}];
                    if obj.Parents{1}.Type == "static"
                        bs = bs([bs.Type] ~= "static");
                    end
                end
            else
                bs = obj.Bodies;
            end

            % The anchor defines the zone frame and is never its own content.
            bs = bs(bs ~= obj.Parents{1});
            obj.Watched = reshape(bs, 1, []);
            obj.WatchedHandles = zeros(1, 0, 'uint64');
            obj.HandlesCollected = false;
            obj.Mask = false(1, numel(obj.Watched));
            obj.EnteredCount = 0;
            obj.ExitedCount = 0;
        end

        function detect(obj, world)
            % One detection tick: recompute the mask, diff against the
            % previous one, update counters and fire callbacks. Shared by the
            % stepped resolveState (with the world) and the on-demand public
            % update() (without it).
            W = obj.Watched;
            if nargin > 1
                inside = obj.computeInside(world);
            else
                inside = obj.computeInside;
            end
            prev = obj.Mask;

            % Entries and exits from the two logical masks - no set operations or maps
            entered = inside & ~prev;
            exited  = ~inside & prev;

            ne = nnz(entered);
            if ne > 0
                obj.EnteredCount = obj.EnteredCount + ne;
                if ~isempty(obj.EnteredFcn)        % fire only when someone listens
                    for b = W(entered)
                        obj.EnteredFcn(obj, b);
                    end
                end
            end

            nx = nnz(exited);
            if nx > 0
                obj.ExitedCount = obj.ExitedCount + nx;
                if ~isempty(obj.ExitedFcn)
                    for b = W(exited)
                        obj.ExitedFcn(obj, b);
                    end
                end
            end

            obj.Mask = inside;
        end

        function [m, P] = massPoints(obj)
            % Masses (1-by-N) and world centers of mass (3-by-N) of the
            % dynamic occupants. Static and kinematic bodies are skipped: a
            % zone on a moving anchor watches static scenery too, and its
            % density-derived Mass would pull the center off the payload.
            % The center of mass is CenterOfMass (body axes) turned by the
            % cached Matrix, without an engine round-trip.
            W = obj.Watched(obj.Mask);
            if ~isempty(W)
                W = W([W.Type] == "dynamic");
            end
            n = numel(W);
            m = zeros(1, n);
            P = zeros(3, n);
            for k = 1:n
                m(k) = W(k).Mass;
                t = W(k).Matrix;
                c = W(k).CenterOfMass;
                P(:, k) = t(13:15)' + [t(1) t(5) t(9); t(2) t(6) t(10); t(3) t(7) t(11)]*c';
            end
        end

        function buildBox(obj)
            % Unit cube centered at the origin, scaled to Size by updateView:
            % the faces as a translucent triangle list, the 12 edges as
            % separate line segments
            V = single([-.5 -.5 -.5; .5 -.5 -.5; .5 .5 -.5; -.5 .5 -.5; ...
                        -.5 -.5  .5; .5 -.5  .5; .5 .5  .5; -.5 .5  .5]');
            F = [1 2 3 1 3 4, 5 6 7 5 7 8, 1 2 6 1 6 5, ...
                 2 3 7 2 7 6, 3 4 8 3 8 7, 4 1 5 4 5 8];
            E = [1 2 2 3 3 4 4 1, 5 6 6 7 7 8 8 5, 1 5 2 6 3 7 4 8];
            layer = phx.internal.choose({'middle', 'front'}, obj.Overlay + 1);
            clr = uint8(obj.Color'*255);
            obj.hFaces = matlab.graphics.primitive.world.TriangleStrip('Parent', obj.Graphics, ...
                'VertexData', V, 'VertexIndices', uint32(F), ...
                'ColorData', [clr; uint8(0.15*255)], 'ColorType', 'truecoloralpha', 'ColorBinding', 'object', ...
                'Layer', layer, 'PickableParts', 'none', 'HitTest', 'off');
            obj.hEdges = matlab.graphics.primitive.world.LineStrip('Parent', obj.Graphics, ...
                'VertexData', V(:, E), 'StripData', uint32(1:2:numel(E) + 1), ...
                'ColorData', [clr; 255], 'ColorBinding', 'object', 'LineWidth', 1, ...
                'Layer', layer, 'PickableParts', 'none', 'HitTest', 'off');
        end

        function mask = computeInside(obj, world)
            % Returns the 1-by-N containment mask over obj.Watched, by the
            % world centers of mass of the bodies. With the world the poses
            % come from the engine in one call, without it from the cached
            % Body.Matrix.
            W = obj.Watched;
            n = numel(W);
            if n == 0
                mask = false(1, 0);
                return
            end

            % Per-zone constants, computed once (not per body):
            % zone world center cz and world rotation Rz = parentR * localR.
            Tp = obj.Parents{1}.Matrix;
            Rp = Tp(1:3, 1:3);
            Rl = phx.internal.Math.rot321(obj.EulerAngles);
            cz = Tp(1:3, 4) + Rp*obj.Position(:);   % 3x1 world center
            Rz = Rp*Rl;                             % 3x3 world orientation
            half = obj.Size(:)/2;                   % 3x1

            % Gather the watched positions once into a 3-by-N matrix, then test
            % them vectorized in the zone-local frame.
            if nargin > 1 && ~obj.HandlesCollected
                hs = [W.ObjectHandle];
                if numel(hs) == n
                    obj.WatchedHandles = hs;
                end
                obj.HandlesCollected = true;
            end
            % The centers of mass in body axes, read every time, since a body
            % may move its CenterOfMass during the run; the origins suffice
            % where they are zero, so the rotations are read only for the
            % others
            C = reshape([W.CenterOfMass], 3, n);
            i = find(any(C, 1));
            offset = ~isempty(i);
            if nargin > 1 && numel(obj.WatchedHandles) == n
                if numel(i) == n
                    % All off their origins: one call for the whole poses
                    T = reshape(phxEngine('get', world, obj.WatchedHandles, 'transform'), 16, n);
                    P = T(13:15, :) + T(1:3, :).*C(1, :) + T(5:7, :).*C(2, :) + T(9:11, :).*C(3, :);
                else
                    % The origins, and the whole poses only of those off them
                    P = phxEngine('get', world, obj.WatchedHandles, 'position');
                    if offset
                        T = reshape(phxEngine('get', world, obj.WatchedHandles(i), 'transform'), 16, []);
                        Ci = C(:, i);
                        P(:, i) = P(:, i) + T(1:3, :).*Ci(1, :) + T(5:7, :).*Ci(2, :) + T(9:11, :).*Ci(3, :);
                    end
                end
            else
                % (scalar indexing into a local copy of Matrix avoids the
                % temporary of Matrix(13:15), see phx.Monopole.bodyPositions)
                P = zeros(3, n);
                for k = 1:n
                    m = W(k).Matrix;
                    P(1, k) = m(13);
                    P(2, k) = m(14);
                    P(3, k) = m(15);
                    if offset
                        P(:, k) = P(:, k) + [m(1) m(5) m(9); m(2) m(6) m(10); m(3) m(7) m(11)]*C(:, k);
                    end
                end
            end
            Dl = Rz'*(P - cz);                      % into zone-local frame
            mask = all(abs(Dl) <= half, 1);        % 1-by-N logical
        end
    end

    methods (Access = protected)
        function valid = checkObject(obj)
            % The zone is anchored to a body, so at least one is needed.
            valid = ~isempty(obj.Parents) && all(cellfun(@isvalid, obj.Parents));
        end

        function valid = initObject(obj, world)
            if obj.SimulationOrder == "none"
                % Passive zone: never stepped, tallied on demand via update().
                % Do NOT rebuild the watch set here - just flag the scene as
                % changed, so a rebuild-heavy run costs O(1) per rebuild. The
                % actual (re)enumeration happens lazily inside update().
                obj.Dirty = true;
            else
                % Active zone: refresh the watch set now and seed the mask
                % from the current state so a rebuild does not re-announce
                % bodies already inside.
                obj.resolveWatched;
                obj.Mask = obj.computeInside;
                obj.Dirty = false;
            end

            valid = obj.checkObject;
        end

        function destroyObject(obj) %#ok<MANU> function prototype
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                cellObjs{i}.detect(world);
            end
        end

        function updateView(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                % Place + scale the unit cube via the hgtransform matrix.
                Tp = obj.Parents{1}.Matrix;
                Rp = Tp(1:3, 1:3);
                Rl = phx.internal.Math.rot321(obj.EulerAngles);
                M = eye(4);
                M(1:3, 1:3) = (Rp*Rl)*diag(obj.Size);
                M(1:3, 4) = Tp(1:3, 4) + Rp*obj.Position(:);
                obj.Graphics.Matrix = M;
            end
        end
    end

end
