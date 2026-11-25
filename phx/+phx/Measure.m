classdef Measure < phx.base.Object
%phx.Measure Relative kinematics between two bodies
%
%   Measure gives the relative position and velocity of two points on two
%   bodies. The values describe the last step; record them over time with
%   phx.Logger.
%
%   m = phx.Measure(bodyA, bodyB) creates the measuring object between the
%   origins of the two bodies.
%
%   m = phx.Measure(___, name, value, ...) creates the measuring object and
%   sets property values according to the given name-value pairs; PointA
%   and PointB set the measuring points in the local frames of the bodies.
%
%   See also phx.Logger, phx.Trace

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private)
        hL
        hM
        Ta = eye(4)
        Tb = eye(4)
        Pa = nan(1, 3)
        Pb = nan(1, 3)
        Vab
    end

    properties (Dependent, SetAccess = private)
        % Distance between the two measuring points
        Distance

        % Vector from the first measuring point to the second, in the
        % global frame
        Position

        % Vector from the first measuring point to the second, in the axes
        % of the first body
        PositionInA

        % Vector from the second measuring point to the first, in the axes
        % of the second body
        PositionInB

        % Velocity of the second measuring point relative to the first, in
        % the global frame (mean over the last step)
        Velocity

        % Velocity, in the axes of the first body
        VelocityInA

        % Velocity with the sign reversed, in the axes of the second body
        VelocityInB
    end

    properties
        % Measuring point in the local frame of the first body
        PointA (1, 3) double = [0 0 0]

        % Measuring point in the local frame of the second body
        PointB (1, 3) double = [0 0 0]
    end

    methods
        function obj = Measure(ParentA, ParentB, Options)
            arguments
                ParentA (1, 1) {mustBeA(ParentA, "phx.Body")}
                ParentB (1, 1) {mustBeA(ParentB, "phx.Body")}
                Options.?phx.Measure
            end

            % Set default values
            obj.SimulationOrder = "after";
            obj.RedrawOrder = "after";
            obj.ParentAxes = ParentA.ParentAxes;

            % Process input arguments; a failure leaves no half-built object
            % attached to the parents
            try
                obj.Parents = addChild([ParentA ParentB], obj);
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon([ParentA ParentB]);
                rethrow(err);
            end

            % Create graphics objects
            clr = uint8([obj.Color*255 255]');
            obj.hL = matlab.graphics.primitive.world.LineStrip('Parent', obj.Graphics, 'LineWidth', 1.0, 'LineStyle', 'dashed', 'ColorBinding', 'object', 'ColorData', clr, 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1), 'PickableParts', 'none');
            obj.hM = matlab.graphics.primitive.world.Marker('Parent', obj.Graphics, 'EdgeColorData', clr, 'Style', 'point', 'Size', 10, 'Layer', phx.internal.choose({'middle', 'front'}, obj.Overlay + 1), 'PickableParts', 'none');
            phx.Measure.resolveState({obj}, Inf);
            phx.Measure.updateView({obj});
        end

        function dist = get.Distance(obj)
            dist = norm(obj.Pb - obj.Pa);
        end

        function pos = get.Position(obj)
            pos = obj.Pb - obj.Pa;
        end

        function pos = get.PositionInA(obj)
            pos = (obj.Ta(1:3, 1:3)'*(obj.Pb - obj.Pa)')';
        end

        function pos = get.PositionInB(obj)
            pos = (obj.Tb(1:3, 1:3)'*(obj.Pa - obj.Pb)')';
        end

        function vel = get.Velocity(obj)
            vel = obj.Vab;
        end

        function vel = get.VelocityInA(obj)
            vel = (obj.Ta(1:3, 1:3)'*obj.Vab')';
        end

        function vel = get.VelocityInB(obj)
            vel = (obj.Tb(1:3, 1:3)'*-obj.Vab')';
        end
    end

    methods (Access = protected)
        function valid = checkObject(obj)
            % A measurement is taken between two bodies, so it needs both.
            valid = numel(obj.Parents) == 2 && all(cellfun(@isvalid, obj.Parents));
        end

        function valid = initObject(obj, world)
            valid = obj.checkObject;
        end

        function destroyObject(obj) %#ok<MANU> function prototype
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};
                
                Ta = obj.Parents{1}.Matrix;
                Tb = obj.Parents{2}.Matrix;
                Pa = phx.internal.transformPoint(Ta, obj.PointA);
                Pb = phx.internal.transformPoint(Tb, obj.PointB);

                obj.Ta = Ta;
                obj.Tb = Tb;

                Vab = ((Pb - Pa) - (obj.Pb - obj.Pa))/dt;
                Vab(isnan(Vab)) = 0;
                obj.Vab = Vab;
                
                obj.Pa = Pa;
                obj.Pb = Pb;
            end
        end

        function updateView(cellObjs, dt, time, world)
            for i = 1:numel(cellObjs)
                obj = cellObjs{i};
                v = single([obj.Pa' obj.Pb']);
                obj.hL.VertexData = v;
                obj.hM.VertexData = v;
            end
        end
    end

end