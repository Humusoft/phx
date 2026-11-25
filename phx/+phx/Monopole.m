classdef Monopole < phx.base.Object
%phx.Monopole Monopole interaction between bodies
%
%   Monopole object allows you to assign a monopole charge to selected bodies.
%   All bodies in the group formed by this object then interact with each
%   other in pairs, along the line joining their origins, via a force of the
%   magnitude
%
%                       c1 * c2
%      F = Attractivity ---------
%                         r^2
%
%   where c1, c2 are the charges (Charge) and r is the distance of the two
%   bodies. A positive F pulls the bodies together, a negative one pushes
%   them apart: with the default Attractivity of -1 opposite charges attract,
%   with the gravitational constant and the masses as charges it is gravity.
%
%   phx.Monopole(bodies) creates a Monopole object and assigns it to all given
%   bodies, thus creating a mutually interacting group.
%
%   phx.Monopole(___, name, value, ...) creates a Monopole object and sets
%   property values according to the given name-value pairs.
%
%   See also phx.Dipole

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private)
        ehs
        hL
        GridPoints
    end

    properties
        % Monopole charge
        % One value per body; a scalar is applied to all bodies (default 1)
        Charge (:, 1) double

        % Attractivity
        % Signed coupling constant of the force law (see the class help):
        % negative values make opposite charges attract (-1 is the default),
        % positive values make like charges attract (e.g. the gravitational
        % constant, with the masses as charges)
        Attractivity (1, 1) double = -1

        % Center of the drawn field arrows (m)
        % Can be moved while the simulation runs, e.g. to follow a body
        VectorFieldCenter (1, 3) double = [0 0 0]

        % Size of the box of drawn field arrows [x y z] (m)
        VectorFieldSize (1, 3) double = [10 10 0]

        % Grid step of the drawn field arrows (m)
        VectorFieldStep (1, 1) double = 1

        % Number of segments of each drawn field line
        VectorSegments (1, 1) double = 4

        % Length of each drawn field line (m)
        VectorLength (1, 1) double = 1
    end

    properties (Dependent, SetAccess = private)
        % Potential energy of the charge pairs (J)
        Energy (1, 1) double
    end

    methods
        function value = get.Energy(obj)
            n = numel(obj.Parents);
            pos = bodyPositions(obj)';
            charge = obj.Charge;
            value = 0;
            for a = 1:(n - 1)
                dp = pos(a+1:end, :) - pos(a, :);
                r = sqrt(sum(dp.^2, 2));
                value = value + sum(charge(a)*charge(a+1:end)./r);
            end
            value = -obj.Attractivity*value;
        end

        function set.VectorFieldCenter(obj, value)
            obj.VectorFieldCenter = value;
            buildGrid(obj);
        end

        function set.VectorFieldSize(obj, value)
            obj.VectorFieldSize = value;
            buildGrid(obj);
        end

        function set.VectorFieldStep(obj, value)
            obj.VectorFieldStep = value;
            buildGrid(obj);
        end

        function set.VectorSegments(obj, value)
            obj.VectorSegments = value;
            buildStrip(obj);
        end

        function obj = Monopole(Parents, Options)
            arguments
                Parents (1, :) {mustBeA(Parents, "phx.Body")}
                Options.?phx.Monopole
            end

            % Set default values
            obj.SimulationOrder = "before";
            obj.RedrawOrder = "after";
            obj.ParentAxes = Parents(1).ParentAxes;

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild(Parents, obj);
                phx.internal.applyArguments(Options, obj);
                n = numel(Parents);
                if isempty(obj.Charge)
                    obj.Charge = ones(n, 1);
                elseif isscalar(obj.Charge)
                    obj.Charge = repmat(obj.Charge, n, 1);
                elseif numel(obj.Charge) ~= n
                    error("phx:Monopole:chargeSize", ...
                        "Charge must have one value per body (%d), or be a scalar; it has %d.", n, numel(obj.Charge));
                end
            catch err
                obj.abandon(Parents);
                rethrow(err);
            end

            % Create graphics objects
            buildGrid(obj);
            count = size(obj.GridPoints, 2);
            seg = obj.VectorSegments + 2;
            obj.hL = matlab.graphics.primitive.world.LineStrip('Parent', obj.Graphics, 'LineWidth', 0.5, 'ColorBinding', 'object', 'ColorData', uint8([obj.Color*255 255]'), 'StripData', uint32(1:seg:(count*seg + 1)), 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1));
            phx.Monopole.updateView({obj}, [], 0, []);
        end
    end

    methods (Access = private)
        function buildGrid(obj)
            % Sample the vector field box; called from the constructor and
            % whenever one of the grid properties really changes
            p = obj.VectorFieldSize/2;
            c = obj.VectorFieldCenter;
            s = obj.VectorFieldStep;
            x = (-p(1):s:p(1)) + c(1);
            y = (-p(2):s:p(2)) + c(2);
            z = (-p(3):s:p(3)) + c(3);
            [gx, gy, gz] = ndgrid(x, y, z);
            obj.GridPoints = [gx(:)'; gy(:)'; gz(:)'];
            buildStrip(obj);
        end

        function buildStrip(obj)
            % Re-cut the line strip into one polyline per grid point
            if ~isempty(obj.hL)
                count = size(obj.GridPoints, 2);
                seg = obj.VectorSegments + 2;
                obj.hL.StripData = uint32(1:seg:(count*seg + 1));
            end
        end

        function pos = bodyPositions(obj)
            % Positions of the bodies as a 3xn array; scalar indexing into a
            % local copy of Matrix avoids the temporary of Matrix(13:15)
            P = obj.Parents;
            n = numel(P);
            pos = zeros(3, n);
            for a = 1:n
                m = P{a}.Matrix;
                pos(1, a) = m(13);
                pos(2, a) = m(14);
                pos(3, a) = m(15);
            end
        end
    end

    methods (Access = protected)
        function valid = initObject(obj, world)
            % Prepare constant data
            P = obj.Parents;
            n = numel(P);
            obj.ehs = zeros(1, n, 'uint64');
            for a = 1:n
                obj.ehs(a) = P{a}.ObjectHandle;
            end

            valid = true;
        end

        function destroyObject(obj)
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                % All positions in one engine call, not Matrix body by body
                pos = phxEngine('get', world, obj.ehs, 'position');
                Fp = phx.internal.computeMonopoleForces(pos, obj.Charge, obj.Attractivity);
                phxEngine('apply', world, obj.ehs, 'centralforce', Fp, false);
            end
        end
        
        function updateView(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                hL = obj.hL;
                grid = obj.GridPoints;
                count = size(grid, 2);
                seg = obj.VectorSegments + 2;

                pos = bodyPositions(obj);
                charge = obj.Charge';
                segLen = obj.VectorLength/obj.VectorSegments;
                XYZ = phx.internal.computeFieldArrows(grid, pos, charge, count, seg, segLen);
                XYZ(isnan(XYZ)) = 0;
                hL.VertexData = single(XYZ);
            end
        end
    end

end