classdef Object < matlab.mixin.SetGetExactNames
%phx.base.Object Superclass for custom simulable objects
%
%   Each object can have multiple children and multiple parents.
%
%   This superclass also defines four abstract methods which must be
%   implemented in the custom derived subclass:
%   - initObject(obj, world) is called each time the execution pipelines
%     are built. It creates the object's counterpart in the physics engine
%     or initializes its state, and returns false to exclude the object
%     from the simulation.
%   - destroyObject(obj) is called once from the destructor (delete). It
%     removes the object's counterpart from the physics engine.
%   - resolveState(cellObjs, dt, time, world), static, is called once per
%     class at each simulation step (including substeps) with all objects
%     of that class in cellObjs, in the order set by the SimulationOrder
%     property.
%   - updateView(cellObjs, dt, time, world), static, is called once per
%     class at each rendering step with all objects of that class in
%     cellObjs, in the order set by the RedrawOrder property.
%   A method that is not needed can have an empty body.

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*MCSUP> OK to access other properties in setters

    % Graphics was tried as a typed WeakHandle property: more problematic and not faster

    properties (SetAccess = protected)
        % Instance of a hgtransform object
        Graphics

        % Objects this object is attached to (cell array of phx.* objects)
        Parents = {}

        % Objects attached to this object (cell array of phx.* objects)
        Children = {}
    end

    properties (SetAccess = protected, Transient)
        % Internal handle to the related object in the engine
        ObjectHandle = []

        % Internal handle of the engine world the object was initialized in
        WorldHandle = []

        % Internal UID for sorting purposes
        UID = 0
    end

    properties (Dependent)
        % Shortcut to the Graphics/hgtransform.Parent property
        ParentAxes
        
        % Shortcut to the Graphics/hgtransform.Visible property
        Visible (1, 1) logical
    end

    properties
        % Color of all the object's graphics
        Color (1, 3) double

        % Draw the object's graphics as overlay, in front of the scene
        Overlay (1, 1) logical = false

        % Defines when the resolveState method is called relative to the main simulation step
        SimulationOrder {mustBeMember(SimulationOrder, ["before", "after", "none"])} = "before"

        % Defines when the updateView method is called relative to the main simulation step
        RedrawOrder {mustBeMember(RedrawOrder, ["before", "after", "none"])} = "after"

        % User data
        UserData = []

        % Optional name (e.g. to identify objects in Simulink)
        Name (1, 1) string
    end

    methods
        function obj = Object()
            obj.Graphics = matlab.graphics.primitive.Transform('Parent', []);
            setappdata(obj.Graphics, 'phxObject', obj);
        end

        function delete(objs)
            for obj = objs
                obj.deleteOne;
            end
        end

        function dispStructure(obj, indent)
        %dispStructure Displays the object structure.
        %
        %   dispStructure(object)
        %
        % See also phx.base.Object.propagate

            arguments
                obj
                indent (1, 1) double = 0
            end

            if obj.Name == ""
                disp(repmat('    ', 1, indent)+"• "+class(obj));
            else
                disp(repmat('    ', 1, indent)+"• "+class(obj)+" ("+obj.Name+")");
            end

            for i = 1:numel(obj.Children)
                obj.Children{i}.dispStructure(indent + 1);
            end
        end

        function propagate(objs, propName, propValue)
        %propagate Sets a property of objects and all their descendants.
        %
        %   propagate(objects, propertyName, propertyValue) sets the given
        %   property of all given objects and all their descendants to the
        %   value.
        %
        % See also phx.base.Object.findBy

            arguments
                objs (1, :)
                propName 
                propValue 
            end

            for obj = objs
                obj.(propName) = propValue;
                for i = 1:numel(obj.Children)
                    obj.Children{i}.propagate(propName, propValue);
                end
            end
        end

        function cobjs = findBy(objs, propName, propValue, className)
        %findBy Finds objects by the value of the given property.
        %
        %   c = findBy(objects, propertyName, propertyValue) returns a
        %   cell array of all objects of any class that have the given
        %   property with the given value.
        %
        %   c = findBy(___, className) searches only through objects of
        %   the given class (default "handle").
        %
        %   The array of found objects is sorted by hierarchy level
        %   (parents before children).
        %
        % See also phx.base.Object.propagate

            arguments
                objs (1, :)
                propName (1, 1) string
                propValue 
                className (1, 1) string = "handle"
            end

            cobjs = sortedBranchObjects(objs);
            id = false(size(cobjs));
            for i = 1:numel(cobjs)
                obj = cobjs{i};
                if ~isa(obj, className) || ~isprop(obj, propName) || ~isequal(obj.(propName), propValue)
                    id(i) = true;
                end
            end
            cobjs(id) = [];
        end

        function sim = getParentSim(obj)
        %getParentSim Returns the simulation the object belongs to.
        %
        %   sim = getParentSim(obj) walks up the parent hierarchy of the
        %   object and returns the phx.Simulation at its root. If the object
        %   is not part of any simulation, an empty value is returned.
        %
        % See also phx.Simulation

            % Follow the first live parent. Parents can be dead: in the middle
            % of a delete cascade, a parent that is still in its destructor
            % is no longer valid
            sim = obj;
            while true
                k = find(cellfun(@isvalid, sim.Parents), 1);
                if isempty(k)
                    break
                end
                sim = sim.Parents{k};
            end
            if ~isa(sim, 'phx.Simulation') || obj == sim
                sim = [];
            end
        end

        function set.ParentAxes(obj, parent)
            obj.Graphics.Parent = parent;
        end

        function parent = get.ParentAxes(obj)
            parent = obj.Graphics.Parent;
        end

        function set.Visible(obj, visible)
            obj.Graphics.Visible = visible;
        end

        function visible = get.Visible(obj)
            if isvalid(obj.Graphics)
                visible = logical(obj.Graphics.Visible); % an OnOffSwitchState on the hgtransform
            else
                visible = false;
            end
        end

        function set.Color(obj, color)
            obj.Color = color;
            for i = 1:numel(obj.Graphics.Children)
                ph = phx.internal.PrimitiveHelper(obj.Graphics.Children(i));
                ph.Color = color;
            end
        end

        function set.Overlay(obj, value)
            % Move the primitives already drawn to the front layer or back;
            % primitives created later take the layer from this property
            obj.Overlay = value;
            layer = phx.internal.choose({'middle', 'front'}, value + 1);
            for ch = obj.Graphics.Children'
                if isprop(ch, 'Layer')
                    ch.Layer = layer;
                end
            end
        end

        function color = get.Color(obj)
            n = numel(obj.Graphics.Children);
            if n > 0
                for i = 1:n
                    ph = phx.internal.PrimitiveHelper(obj.Graphics.Children(i));
                    color = ph.Color;
                    if ~isempty(color)
                        return
                    end
                end
            else
                color = obj.Color;
            end
        end
    end

    methods (Access = protected)
        function objs = addParent(objs, parent, validationClass)
            arguments
                objs 
                parent
                validationClass (1, 1) string = ""
            end

            if ~iscell(objs)
                objs = num2cell(objs);
            end
            for i = 1:numel(objs)
                obj = objs{i};
                if validationClass ~= ""
                    mustBeA(obj, validationClass);
                end
                id = cellfun(@(c) c == parent, obj.Parents, "UniformOutput", 1);
                if any(id)
                    warning("phx:Object:duplicateParent", "This parent is already associated with the object.");
                else
                    obj.Parents{end + 1} = parent;
                end
            end
        end

        function objs = addChild(objs, child, validationClass)
            arguments
                objs 
                child 
                validationClass (1, 1) string = ""
            end

            if ~iscell(objs)
                objs = num2cell(objs);
            end
            for i = 1:numel(objs)
                obj = objs{i};
                if validationClass ~= ""
                    mustBeA(obj, validationClass);
                end
                id = cellfun(@(c) c == child, obj.Children, "UniformOutput", 1);
                if any(id)
                    warning("phx:Object:duplicateChild", "This child is already associated with the object.");
                else
                    obj.Children{end + 1} = child;
                end
            end
        end

        function abandon(obj, parents)
            % Undo a failed construction: detach the object from the parents
            % it was being added to and delete it, so that no half-built
            % object stays behind in their Children. Call it from the catch
            % block of a constructor, then rethrow.
            if ~iscell(parents)
                parents = num2cell(parents);
            end
            live = cellfun(@(p) isa(p, "phx.base.Object") && isvalid(p), parents);
            removeChild(parents(live), obj);
            delete(obj);
        end

        function removeChild(objs, child)
            for i = 1:numel(objs)
                obj = objs{i};
                if ~isvalid(obj)
                    continue % gone already, or in its own destructor
                end
                id = cellfun(@(c) c == child, obj.Children, "UniformOutput", 1);
                obj.Children(id) = [];
            end
        end

        function removeParent(objs, parent)
            for i = 1:numel(objs)
                obj = objs{i};
                if ~isvalid(obj)
                    % Deleted earlier in this cascade: a child that also hangs
                    % on another child of the parent goes with that one
                    continue
                end
                id = cellfun(@(c) c == parent, obj.Parents, "UniformOutput", 1);
                obj.Parents(id) = [];

                % Losing a parent can leave an object without the inputs it
                % needs: a joint with a single body is something that could
                % not have been built in the first place. It goes now, while
                % the parent it still references is in the engine for it to
                % let go of.
                if ~obj.checkObject
                    delete(obj);
                end
            end
        end

        function cellObjs = sortedBranchObjects(objs)
            % Level by level; children gathered in cells and concatenated
            % once, because growing a cell of handles is quadratic
            lev1 = num2cell(objs);
            levels = {lev1};
            while ~isempty(lev1)
                kids = cell(1, numel(lev1));
                for c = 1:numel(lev1)
                    kids{c} = lev1{c}.Children;
                end
                lev1 = [kids{:}];
                levels{end + 1} = lev1; %#ok<AGROW> one per level
            end
            cellObjs = [levels{:}];

            % An object reached along several paths is listed once per path.
            % Keep its deepest (last) occurrence: that is below every one of
            % its parents, so the list stays sorted parents before children.
            n = numel(cellObjs);
            for i = 1:n
                cellObjs{i}.UID = i;
            end
            uid = zeros(1, n);
            for i = 1:n
                uid(i) = cellObjs{i}.UID;
            end
            cellObjs = cellObjs(uid == 1:n);
        end
    end

    methods (Access = protected)
        function deleteOne(obj)
            % Body of the destructor for a single object. It lives in its own
            % function so that the pipeline hold below is released by onCleanup
            % on the way out, whether that is a normal return or an error.
            parentSim = obj.getParentSim;
            if ~isempty(parentSim)
                % Deleting this object changes the object graph, so the
                % pipelines have to be rebuilt afterwards - and it can cascade
                % into deleting others, each of which would rebuild them
                % again. The hold collapses the lot into the single rebuild
                % that the release performs on the way out.
                parentSim.holdPipelines;
                held = onCleanup(@() parentSim.releasePipelines); %#ok<NASGU>
            end

            % Detach from the object graph first, while this object is
            % still there to be referenced. Anything that has to follow it
            % out of the engine gets its chance here: a constraint keeps
            % raw references to both of its bodies, and removing it once
            % either body is gone is not safe.

            % Remove this object from its parents' children
            removeChild(obj.Parents, obj);

            % Remove this object from children's parents, deleting those
            % that cannot work without it
            removeParent(obj.Children, obj);

            % Perform class-specific destroy tasks
            obj.destroyObject;

            % Delete graphics objects
            delete(obj.Graphics);
        end

        function valid = checkObject(obj) %#ok<MANU>
        %checkObject Reports whether the object has what it needs to run.
        %
        %   Side-effect-free predicate answering one question: are this
        %   object's inputs - above all its Parents - sufficient for it to
        %   take part in a simulation? It is safe to call at any time, and
        %   initObject calls it before building anything.
        %
        %   Objects that need nothing in particular (a phx.Resistance acts on
        %   whatever is there) inherit this default and are always ready. A
        %   phx.base.Joint needs exactly two live bodies, so it overrides it.
        %
        %   Note that initObject may still return false for an object this
        %   accepts, when the construction itself fails - a phx.Body with no
        %   shape to build from, for instance. checkObject is about the
        %   inputs, initObject about the result.
        %
        % See also phx.base.Object.initObject, phx.base.Joint

            valid = true;
        end
    end

    methods (Abstract, Access = protected)
        % Initialize the object or its engine counterpart; return false to
        % exclude it
        valid = initObject(obj, world)

        % Destroy the object's engine counterpart
        destroyObject(obj)
    end

    methods (Abstract, Static, Access = protected)
        % Advance a batch of objects of one class by a (sub)step
        resolveState(cellObjs, dt, time, world)

        % Update graphic objects
        updateView(cellObjs, dt, time, world)
    end

end