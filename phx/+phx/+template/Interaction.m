classdef Interaction < phx.base.Object
%phx.template.Interaction Template for a custom interaction between two bodies
%
%   This class is a starting point for writing your own simulable object.
%   Copy the file into a folder of your own, rename the class, replace the
%   two remaining references to phx.template.Interaction inside it and
%   change the computation and the drawing to suit.
%
%   obj = phx.template.Interaction(bodyA, bodyB) works as it is: it pulls
%   the two bodies towards each other by a constant force and draws a line
%   between them.
%
%   obj = phx.template.Interaction(___, Name, Value, ...) sets properties
%   as name-value pairs, e.g. "Force" (N, default 10; negative repels).
%
%   See also phx.base.Object, phx.Function, phx.Spring

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD,*INUSL,*MANU> OK to see the full list of arguments of every method

    properties (Access = private)
        % Private properties - for internal use only
        hL
    end

    properties (SetAccess = private)
        % Read-only properties - cannot be changed by the user
    end

    properties
        % Public properties - fully user accessible
        Force (1, 1) double = 10
    end

    methods
        function obj = Interaction(ParentA, ParentB, Options)
        % This function shows a typical constructor of an interaction
        % between two bodies

            arguments
                ParentA (1, 1) {mustBeA(ParentA, "phx.Body")}
                ParentB (1, 1) {mustBeA(ParentB, "phx.Body")}
                Options.?phx.template.Interaction
            end

            % You can specify when the computational and rendering methods
            % of this interaction will be executed in relation to the
            % engine's simulation step
            obj.SimulationOrder = "before";
            obj.RedrawOrder = "after";

            % The interaction usually takes the rendering target from one
            % of the parent objects
            obj.ParentAxes = ParentA.ParentAxes;

            % Using the protected method of the phx.base.Object superclass to
            % correctly bind this object to its parents, then process the
            % optional name-value arguments. If either fails, abandon undoes
            % the binding, so no half-built object stays with the parents.
            try
                obj.Parents = addChild([ParentA ParentB], obj);
                phx.internal.applyArguments(Options, obj);
            catch err
                obj.abandon([ParentA ParentB]);
                rethrow(err);
            end

            % If the interaction is to have a graphic form, it is advisable
            % to create all necessary graphic objects here and then just
            % update their state in the rendering method
            obj.hL = line(obj.Graphics, [NaN NaN], [NaN NaN], [NaN NaN], "LineWidth", 2.0);

            % Call the rendering method to draw the initial state of the
            % interaction
            phx.template.Interaction.updateView({obj});
        end
    end

    methods (Access = protected)
        function valid = checkObject(obj)
            % Report whether the object has the inputs it needs, which is
            % usually a question about its Parents. This must stay free of
            % side effects: it is also asked whenever the object graph
            % changes, not only while the simulation is being built.
            valid = numel(obj.Parents) == 2 && all(cellfun(@isvalid, obj.Parents));
        end

        function valid = initObject(obj, world)
            % If needed, it is possible to initialize the default state of
            % the object here (e.g. create auxiliary lookup tables) or
            % communicate with the engine

            % The object reports through checkObject whether it is usable
            valid = obj.checkObject;
        end

        function destroyObject(obj)
            % If needed, it is possible to perform tasks related to object
            % destruction here
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
        % This is a typical form of the computational method. The inputs
        % are a cell array of all objects of this class in the scene, the
        % current time step, the time and the engine world handle.
        %
        % This method is called once per substep (unless SimulationOrder is
        % "none") and must perform the calculation for all passed objects.

            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                A = obj.Parents{1};
                B = obj.Parents{2};
    
                distanceVec = B.Position - A.Position;
                directionVec = distanceVec./norm(distanceVec);
                F = directionVec*obj.Force;

                A.applyForce(F, [0 0 0], false, true);
                B.applyForce(-F, [0 0 0], false, true);
            end
        end

        function updateView(cellObjs, dt, time, world)
        % This is a typical form of the rendering method. The inputs are a
        % cell array of all objects of this class in the scene, the current
        % time step, the time and the engine world handle.
        %
        % This method is called on every redraw (unless RedrawOrder is
        % "none") and must perform the rendering for all passed objects.

            for i = 1:numel(cellObjs)
                obj = cellObjs{i};

                pa = obj.Parents{1}.Position;
                pb = obj.Parents{2}.Position;

                lineObj = obj.hL;
                lineObj.XData = [pa(1) pb(1)];
                lineObj.YData = [pa(2) pb(2)];
                lineObj.ZData = [pa(3) pb(3)];
            end
        end
    end

end