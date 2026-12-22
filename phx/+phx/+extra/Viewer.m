classdef Viewer < handle
%phx.extra.Viewer Interactive scene viewer
%
%   viewer = phx.extra.Viewer attaches a viewer to the current axes (gca).
%   viewer = phx.extra.Viewer(ax) attaches it to the axes ax.
%   viewer = phx.extra.Viewer("clear") clears the current figure and
%   creates new UIAxes in it; "newfigure" creates them in a new uifigure.
%   viewer = phx.extra.Viewer(___, Name=Value) also sets properties.
%   [viewer, ax] = phx.extra.Viewer(___) also returns the axes used.
%
%   Mouse navigation
%   - left button: pan or move selected object
%   - middle button: orbit or rotate selected object
%   - right button: context menu
%   - scroll wheel: zoom
%   - shift+scroll wheel: field of view
%   - double click: select or deselect a body, or run its OnDoubleClickFcn
%
%   Edit mode (for a selected body)
%   - If you click directly on an axis of the editing gizmo, you can move
%     or rotate the body relative to that axis.
%
%   Keyboard navigation (enabled by ArrowsEnable and WASDEnable)
%   - arrow keys: camera panning
%   - WASD keys: camera movement
%
%   Function keys
%   - F1: show help
%   - F2: lighting mode (headlight/studio/none)
%   - F3: view mode (texture/axis/plain)
%   - F5: free run (start/stop)
%   - Home: default view
%   - PgUp/PgDown: cycle through basic views
%
%   See also phx.Simulation

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^
    
%#ok<*MCSUP> OK to access other properties in setters
%#ok<*INUSD> OK to see the full list of arguments for callbacks

    properties (Access = private)
        ContextMenu

        Shift = false
        PressedKeys = [0 0 0 0 0 0 0 0]
        LastIntersectionPoint = [0 0 0]
        LastHitPoint = [0 0]
        CursorPoint = [NaN NaN NaN]
        DragOffset = [0 0 0]
        LastHitObject = []
        PreviousBodyState = ""
        NavMode = "none"
        BasicViewID = 0
        DragAxis = [0 0 1]
        FreeRunPrevTime = tic

        % Additional objects
        FreerunSim = []
        Triad = []
        Lights = gobjects(0)
        SkySphere = []
        HUD = []

        % Timers and menus
        AnimationTimer = []
        FreerunTimer = []
        SceneItems = gobjects(0)
    end

    properties (SetAccess = private, WeakHandle)
        % Viewer figure
        Figure matlab.ui.Figure

        % Viewer axes
        Axes matlab.graphics.axis.Axes
    end

    properties (SetAccess = private)
        % Currently selected body (empty if none). Selection is toggled by
        % double-clicking a body that has no OnDoubleClickFcn, or
        % programmatically via the select and
        % deselect methods. While a body is selected it is temporarily set to
        % the kinematic type so it can be dragged without falling.
        SelectedBody = []
    end

    properties
        % Default camera position (where you can return using the Home key)
        DefaultCameraPosition (1, 3) double = [60 -60 15];

        % Default camera target (where you can return using the Home key)
        DefaultCameraTarget (1, 3) double = [0 0 0];

        % Default camera view angle (restored by the Home key)
        DefaultCameraViewAngle (1, 1) double = 30;

        % Viewing mode: "texture" (sky sphere), "axis" (axes with grid) or
        % "plain" (neither)
        ViewMode {mustBeMember(ViewMode, ["texture", "plain", "axis"])} = "texture"

        % Background texture in equirectangular projection: an image file
        % or the name of a built-in texture ("sky", "nebula", "gradient",
        % "hall", "checker" or "tiles"); left empty, "sky" is loaded
        Texture (1, 1) string = ""

        % Lighting mode ("studio" is three world-fixed lights, "headlight" is
        % a single light at the camera, "none" for custom lighting)
        Lighting {mustBeMember(Lighting, ["studio", "headlight", "none"])} = "headlight"

        % Enable camera panning using arrow keys
        ArrowsEnable (1, 1) logical = false

        % Enable camera movement using WASD keys
        WASDEnable (1, 1) logical = false

        % Restrict mouse navigation to the active area of the parent axes
        RestrictedNavigation (1, 1) logical = false

        % Sky sphere radius as a multiple of the camera distance from the
        % origin
        SkySphereSize = 4;

        % Free run step size (simulation time per timer tick, s)
        FreeRunStep (1, 1) double = 0.05;

        % Free run speed factor (1 for real-time, Inf for maximal speed)
        FreeRunSpeed (1, 1) double = 1;

        % Callback fired whenever the selection changes (select or deselect).
        % It is invoked as fcn(viewer); read the SelectedBody property to get
        % the new selection. Intended for embedding the viewer in apps.
        SelectionChangedFcn = []

        % Show the Clear, Load model and Save model commands in the Scene
        % context menu. Apps that embed the viewer and manage the scene
        % themselves turn them off.
        SceneMenu (1, 1) logical = true
    end

    properties (Dependent)
        % Current camera position. Set it here rather than on the axes, so
        % that the headlight and the sky sphere follow.
        CameraPosition (1, 3) double

        % Current camera target. Set it here rather than on the axes, so
        % that the navigation triad follows.
        CameraTarget (1, 3) double

        % Figure position
        Position (1, 4) double
    end

    methods
        function [obj, ParentAxes] = Viewer(ParentAxes, Options)
            arguments
                ParentAxes = []
                Options.?phx.extra.Viewer
            end

            if isempty(ParentAxes)
                ParentAxes = gca;
            elseif ParentAxes == "clear"
                ParentAxes = uiaxes(clf, 'Units', 'normalized', 'Position', [0.1 0.1 0.8 0.8]);
            elseif ParentAxes == "newfigure"
                ParentAxes = uiaxes(uifigure, 'Units', 'normalized', 'Position', [0.1 0.1 0.8 0.8]);
            end

            obj.Axes = ParentAxes;

            % Find the very top parent (e.g. in apps)
            parentFigure = ParentAxes.Parent;
            while ~isa(parentFigure, 'matlab.ui.Figure')
                parentFigure = parentFigure.Parent;
            end
            obj.Figure = parentFigure;

            % Replace any previous viewer of this figure
            delete(getappdata(obj.Figure, 'phxViewer'));
            setappdata(obj.Figure, 'phxViewer', obj);
            setappdata(obj.Axes, 'phxAxes', true); 

            % Assign navigation callbacks
            obj.Figure.WindowButtonDownFcn = @obj.navBtnDown;
            obj.Figure.WindowButtonUpFcn = @obj.navBtnUp;
            obj.Figure.WindowButtonMotionFcn = @obj.navMotion;
            obj.Figure.WindowKeyPressFcn = @obj.navKeyPress;
            obj.Figure.WindowKeyReleaseFcn = @obj.navKeyRelease;
            obj.Figure.WindowScrollWheelFcn = @obj.navScrollWheel;

            % Axes that already hold a scene keep their current view as the
            % default
            if ~isempty(obj.Axes.Children)
                obj.DefaultCameraTarget = obj.CameraTarget;
                obj.DefaultCameraPosition = obj.CameraPosition;
                obj.DefaultCameraViewAngle = obj.Axes.CameraViewAngle_I;
            end

            % Set default 3D view settings
            obj.Axes.Interactions = [];
            obj.Axes.Toolbar = [];
            obj.Axes.Visible = false;
            obj.Axes.NextPlot = 'add';
            obj.Axes.Clipping = false;
            obj.Axes.DataAspectRatio = [1 1 1];
            obj.Axes.XGrid = true;
            obj.Axes.YGrid = true;
            obj.Axes.ZGrid = true;
            obj.Axes.XLimitMethod = 'tight';
            obj.Axes.YLimitMethod = 'tight';
            obj.Axes.ZLimitMethod = 'tight';
            obj.Axes.Projection = 'perspective';

            % Prepare context menu
            obj.ContextMenu = uicontextmenu(obj.Figure);
            uimenu(obj.ContextMenu, 'Text', 'Look At', 'MenuSelectedFcn', @obj.menuLookAt);
            sub = uimenu(obj.ContextMenu, 'Text', 'View');
                uimenu(sub, 'Text', 'Take snapshot', 'MenuSelectedFcn', @obj.menuSnapshot);
                uimenu(sub, 'Text', 'Show camera coordinates...', 'MenuSelectedFcn', @obj.menuCamera);
            uimenu(obj.ContextMenu, 'Text', 'Material...', 'Separator', 'on', 'MenuSelectedFcn', @obj.menuChangeColor);
            uimenu(obj.ContextMenu, 'Text', 'Properties...', 'MenuSelectedFcn', @obj.menuProps);
            uimenu(obj.ContextMenu, 'Text', 'Info...', 'MenuSelectedFcn', @obj.menuInfo);
            uimenu(obj.ContextMenu, 'Text', 'Expose in workspace', 'Separator', 'on', 'MenuSelectedFcn', @obj.menuExpose);
            sub = uimenu(obj.ContextMenu, 'Text', 'Additional graphics');
                uimenu(sub, 'Text', 'Center of gravity', 'MenuSelectedFcn', @obj.menuAdditionalCenter);
                uimenu(sub, 'Text', 'Coordinate system', 'MenuSelectedFcn', @obj.menuAdditionalCoordSys);
                uimenu(sub, 'Text', 'Convex hull', 'MenuSelectedFcn', @obj.menuAdditionalConvHull);
            sub = uimenu(obj.ContextMenu, 'Text', 'Scene', 'Separator', 'on');
                obj.SceneItems = [
                    uimenu(sub, 'Text', 'Clear', 'Separator', 'on', 'MenuSelectedFcn', @(~, ~) obj.cla)
                    uimenu(sub, 'Text', 'Load model...', 'MenuSelectedFcn', @obj.menuLoad)
                    uimenu(sub, 'Text', 'Save model...', 'MenuSelectedFcn', @obj.menuSave)];
                uimenu(sub, 'Text', 'Change environment...', 'Separator', 'on', 'MenuSelectedFcn', @obj.menuChangeTexture);

            % Sky sphere
            obj.SkySphere = hgtransform(obj.Axes, 'Tag', 'phxViewer');
            obj.SkySphere.Matrix([1 6 11]) = norm(obj.CameraPosition)*obj.SkySphereSize;
            [V, N, F, T] = phx.internal.Geometry.sphere(2, 48);
            T(:, 1) = 1 - T(:, 1); % the sky is seen from inside, mirrored
            vertices = single(V');
            normals = single(N');
            faces = uint32(F');
            uvs = single(T');
            tx = matlab.graphics.primitive.world.Texture('SamplingFilter', 'bilinear');
            matlab.graphics.primitive.world.TriangleStrip('Parent', obj.SkySphere, 'VertexIndices', faces(:)', 'VertexData', vertices, 'NormalData', normals, 'ColorData', uvs, 'ColorType', 'texturemapped', 'ColorBinding', 'interpolated', 'Texture', tx, 'NormalBinding', 'interpolated', 'AmbientStrength', 1, 'DiffuseStrength', 0, 'SpecularStrength', 0, 'HitTest', 'on', 'Layer', 'back');

            % Triad
            obj.Triad = hgtransform(obj.Axes, 'Visible', false, 'Tag', 'phxViewer');
            matlab.graphics.primitive.world.LineStrip('Parent', obj.Triad, 'ColorData', uint8([255 255 255 255]'), 'ColorBinding', 'object', 'LineWidth', 4, 'VertexData', single([0 1 0 0 0 0; 0 0 0 1 0 0; 0 0 0 0 0 1]), 'Layer', 'front');
            matlab.graphics.primitive.world.LineStrip('Parent', obj.Triad, 'ColorData', uint8([255 0 0 255]'), 'ColorBinding', 'object', 'LineWidth', 2, 'VertexData', single([0.02 0.98; 0 0; 0 0]), 'Layer', 'front');
            matlab.graphics.primitive.world.LineStrip('Parent', obj.Triad, 'ColorData', uint8([0 204 0 255]'), 'ColorBinding', 'object', 'LineWidth', 2, 'VertexData', single([0 0; 0.02 0.98; 0 0]), 'Layer', 'front');
            matlab.graphics.primitive.world.LineStrip('Parent', obj.Triad, 'ColorData', uint8([0 0 255 255]'), 'ColorBinding', 'object', 'LineWidth', 2, 'VertexData', single([0 0; 0 0; 0.02 0.98]), 'Layer', 'front');

            % Timers
            obj.AnimationTimer = timer('Period', 0.05, 'ExecutionMode', 'fixedSpacing', 'TimerFcn', @obj.animatedNavigation, 'Tag', 'phxViewer');
            obj.FreerunTimer = timer('Period', 0.01, 'ExecutionMode', 'fixedSpacing', 'TimerFcn', @obj.freeRun, 'Tag', 'phxViewer');

            % Set input name/value pairs
            phx.internal.applyArguments(Options, obj);

            % Axes delete callback
            obj.Axes.DeleteFcn = @obj.axesDeleted;

            obj.Axes.Camera.DepthSort = 'on'; % can be off when there are only low-level objects in the scene

            % Apply initial view settings
            obj.ViewMode = obj.ViewMode;
            if obj.Texture == ""
                obj.Texture = "sky";
            end
            if ~isfield(Options, "Lighting")
                obj.Lighting = obj.Lighting;
            end
            obj.basicView("home");
        end

        function close(objs)
        %close Closes the viewer figure and deletes the viewer.
        %
        %   close(viewer) closes the figure of each viewer in the array
        %   and deletes the viewer.
        %
        % See also phx.extra.Viewer

            arguments
                objs (1, :) phx.extra.Viewer
            end

            for obj = objs
                close(obj.Figure);
                delete(obj);
            end
        end

        function select(obj, body)
        %select Selects a body for interactive editing.
        %
        %   select(viewer, body) selects the given phx.Body. Any previously
        %   selected body is deselected first. The selected body is shown with
        %   an editing gizmo and is temporarily switched to the kinematic type
        %   so it can be dragged or rotated without falling. Use deselect to
        %   restore its original type.
        %
        % See also phx.extra.Viewer.deselect, phx.extra.Viewer.SelectedBody

            arguments
                obj
                body (1, 1) phx.Body
            end

            if ~isempty(obj.SelectedBody)
                obj.deselect;
            end
            obj.SelectedBody = body;
            obj.PreviousBodyState = body.Type;
            body.Type = "kinematic";
            body.guide("edit", "on");
            obj.notifySelection;
        end

        function basicView(obj, view)
        %basicView Sets the camera to a named or indexed standard view.
        %
        %   basicView(viewer, "home") restores the default (home) view.
        %   basicView(viewer, "next") / basicView(viewer, "previous") cycle
        %   through the basic views (front/right/back/left/top/bottom).
        %
        %   basicView(viewer, id) selects a view by its number: 0 is the home
        %   view, 1 to 6 the basic views in the order above.
        %
        % See also phx.extra.Viewer

            if isnumeric(view)
                if ~isscalar(view) || ~ismember(view, 0:6)
                    error("phx:Viewer:badView", "A view id must be an integer from 0 to 6.");
                end
                obj.BasicViewID = view;
            else
                switch lower(string(view))
                    case "home"
                        obj.BasicViewID = 0;
                    case "next"
                        if obj.BasicViewID < 6
                            obj.BasicViewID = obj.BasicViewID + 1;
                        else
                            obj.BasicViewID = 1;
                        end
                    case "previous"
                        if obj.BasicViewID > 1
                            obj.BasicViewID = obj.BasicViewID - 1;
                        else
                            obj.BasicViewID = 6;
                        end
                    otherwise
                        error("phx:Viewer:badView", ...
                            "Unknown view ""%s""; use ""home"", ""next"", ""previous"" or an id from 0 to 6.", string(view));
                end
            end

            len = norm(obj.CameraPosition - obj.CameraTarget);
            switch obj.BasicViewID
                case 0
                    obj.CameraTarget = obj.DefaultCameraTarget;
                    obj.CameraPosition = obj.DefaultCameraPosition;
                    obj.Axes.CameraUpVector = [0 0 1];
                    obj.Axes.CameraViewAngle = obj.DefaultCameraViewAngle;
                case 1
                    obj.CameraPosition = obj.CameraTarget + [0 -len 0];
                    obj.Axes.CameraUpVector = [0 0 1];
                case 2
                    obj.CameraPosition = obj.CameraTarget + [len 0 0];
                    obj.Axes.CameraUpVector = [0 0 1];
                case 3
                    obj.CameraPosition = obj.CameraTarget + [0 len 0];
                    obj.Axes.CameraUpVector = [0 0 1];
                case 4
                    obj.CameraPosition = obj.CameraTarget + [-len 0 0];
                    obj.Axes.CameraUpVector = [0 0 1];
                case 5
                    obj.CameraPosition = obj.CameraTarget + [0 0 len];
                    obj.Axes.CameraUpVector = [0 1 0];
                case 6
                    obj.CameraPosition = obj.CameraTarget + [0 0 -len];
                    obj.Axes.CameraUpVector = [0 1 0];
            end
        end

        function deselect(obj)
        %deselect Deselects the currently selected body.
        %
        %   deselect(viewer) removes the editing gizmo and restores the
        %   original type of the currently selected body. Does nothing if no
        %   body is selected.
        %
        % See also phx.extra.Viewer.select, phx.extra.Viewer.SelectedBody

            if isempty(obj.SelectedBody)
                return
            end
            if isvalid(obj.SelectedBody)
                obj.SelectedBody.guide("edit", "off");
                obj.SelectedBody.Type = obj.PreviousBodyState;
            end
            obj.SelectedBody = [];
            obj.notifySelection;
        end

        function set.ViewMode(obj, mode)
            obj.ViewMode = mode;
            switch mode
                case "plain"
                    obj.Axes.Visible = false;
                    obj.SkySphere.Visible = false;
                    set(obj.Axes, "XLimMode", "manual", "YLimMode", "manual", "ZLimMode", "manual");
                case "axis"
                    obj.Axes.Visible = true;
                    obj.SkySphere.Visible = false;
                    set(obj.Axes, "XLimMode", "auto", "YLimMode", "auto", "ZLimMode", "auto");
                case "texture"
                    obj.Axes.Visible = false;
                    obj.SkySphere.Visible = true;
                    set(obj.Axes, "XLimMode", "manual", "YLimMode", "manual", "ZLimMode", "manual");
            end
            
            unknownLimits = true;
            if obj.ViewMode == "axis"
                % Objects without a boundingBox method do not count
                bbox = [Inf Inf Inf; -Inf -Inf -Inf];
                for found = phx.Simulation.findTopLevel(obj.Axes)
                    if ismethod(found{1}, "boundingBox")
                        b = found{1}.boundingBox;
                        bbox = [min(bbox(1, :), b(1, :)); max(bbox(2, :), b(2, :))];
                    end
                end
                if all(isfinite(bbox), "all")
                    obj.Axes.XLim = bbox(1:2);
                    obj.Axes.YLim = bbox(3:4);
                    obj.Axes.ZLim = bbox(5:6);
                    unknownLimits = false;
                end
            end

            if unknownLimits
                r = norm(obj.CameraPosition)*obj.SkySphereSize;
                obj.Axes.XLim = [-1 1]*r;
                obj.Axes.YLim = [-1 1]*r;
                obj.Axes.ZLim = [-1 1]*r;
            end
        end

        function set.Texture(obj, fileName)
            % Resolve texture file
            if ~isfile(fileName)
                % Fall back to the built-in textures in assets/
                testName = strrep(mfilename("fullpath"), mfilename, "assets/"+lower(fileName)+".*");
                defTexture = dir(testName);
                if ~isempty(defTexture)
                    fileName = fullfile(defTexture(1).folder, defTexture(1).name);
                else
                    error("phx:Viewer:fileNotFound", "File '%s' is not an existing file or name of a default texture.", fileName);
                end
            end

            % Read image
            texture = imread(fileName);

            % Apply texture
            texture(:, :, 4) = uint8(255);
            texture = permute(texture, [3 2 1]);
            obj.SkySphere.Children(1).Texture.CData = texture;
            obj.Texture = fileName;
        end

        function set.Lighting(obj, value)
            obj.Lighting = value;

            delete(obj.Lights);
            obj.Lights = gobjects(0);

            switch value
                case "headlight"
                    obj.Lights = light(obj.Axes, 'Style', 'infinite', 'Tag', 'phxViewer', 'Position', obj.Axes.CameraPosition);
                case "studio"
                    obj.Lights(1) = light(obj.Axes, 'Style', 'infinite', 'Tag', 'phxViewer', 'Position', [0.4545 -0.4545  0.7660], 'Color', [0.8317 0.7984 0.7485]); % key
                    obj.Lights(2) = light(obj.Axes, 'Style', 'infinite', 'Tag', 'phxViewer', 'Position', [-0.6124  0.6124  0.5000], 'Color', [0.4292 0.4591 0.4990]); % back
                    obj.Lights(3) = light(obj.Axes, 'Style', 'infinite', 'Tag', 'phxViewer', 'Position', [0.4830  0.8365  0.2588], 'Color', [0.2329 0.2503 0.2911]); % fill
                case "none"
                    % without lights
            end
        end

        function pos = get.CameraPosition(obj)
            pos = obj.Axes.CameraPosition_I;
        end

        function set.CameraPosition(obj, pos)
            obj.Axes.CameraPosition = pos;
            if obj.Lighting == "headlight"
                obj.Lights.Position = pos;
            end

            % Update sky sphere scale
            r = norm(pos)*obj.SkySphereSize;
            obj.SkySphere.Matrix([1 6 11]) = [r r r];
        end

        function pos = get.CameraTarget(obj)
            pos = obj.Axes.CameraTarget_I;
        end

        function set.CameraTarget(obj, pos)
            obj.Axes.CameraTarget = pos;

            % Update triad scale and position
            u = obj.Axes.CameraTarget_I - obj.Axes.CameraPosition_I;
            scl = [1 1 1]*0.05*norm(u);
            obj.Triad.Matrix([1 6 11 13 14 15]) = [scl pos];
        end

        function pos = get.Position(obj)
            pos = obj.Figure.Position;
        end

        function set.Position(obj, pos)
            obj.Figure.Position = pos;
        end

        function set.SceneMenu(obj, value)
            obj.SceneMenu = value;
            set(obj.SceneItems(isvalid(obj.SceneItems)), 'Visible', value);
        end

        function cla(obj)
        %cla Clears the scene from the viewer axes.
        %
        %   cla(viewer) deselects the selected body and deletes everything
        %   drawn in the viewer axes except the viewer's own graphics (the
        %   sky sphere, the triad and the lights).
        %
        % See also phx.extra.Viewer

            % Deselect first, so that SelectionChangedFcn reports the change
            % before the selected body disappears with the others
            obj.deselect;
            n = numel(obj.Axes.Children);
            id = true(1, n);
            for i = 1:n
                id(i) = obj.Axes.Children(i).Tag ~= "phxViewer";
            end
            delete(obj.Axes.Children(id));
            obj.LastHitObject = [];
        end

        function delete(obj)
            % Delete timers
            if ~isempty(obj.AnimationTimer) && isvalid(obj.AnimationTimer)
                stop(obj.AnimationTimer);
                delete(obj.AnimationTimer);
            end
            if ~isempty(obj.FreerunTimer) && isvalid(obj.FreerunTimer)
                stop(obj.FreerunTimer);
                delete(obj.FreerunTimer);
            end

            % Delete the free-run simulation
            delete(obj.FreerunSim);
            obj.FreerunSim = [];

            if isvalid(obj.Figure)
                % Remove mouse callbacks
                obj.Figure.WindowButtonDownFcn = [];
                obj.Figure.WindowButtonUpFcn = [];
                obj.Figure.WindowButtonMotionFcn = [];
                obj.Figure.WindowScrollWheelFcn = [];

                % Remove keyboard callbacks
                obj.Figure.WindowKeyPressFcn = [];
                obj.Figure.WindowKeyReleaseFcn = [];
                obj.Figure.KeyPressFcn = [];
                obj.Figure.KeyReleaseFcn = [];

                % Delete internal objects
                delete(obj.SkySphere);
                delete(obj.Lights);
                delete(obj.Triad);
            end
        end

        function displayText(obj, text, mode, maxLines, fontSize, fontColor)
        %displayText Shows a text overlay (HUD) in the corner of the viewer.
        %
        %   displayText(viewer, text) shows the given text. The text can be
        %   a single string or a column vector of strings, one element per
        %   line.
        %
        %   displayText(viewer, "") removes the overlay.
        %
        %   displayText(viewer, text, mode) controls how the text is combined
        %   with the current content:
        %   - "replace" (default) overwrites the overlay,
        %   - "replacelast" overwrites only the last line,
        %   - "below" appends the lines under the current content (scrolling
        %     up, like a log),
        %   - "above" inserts the lines above the current content.
        %
        %   displayText(viewer, text, mode, maxLines) keeps at most maxLines
        %   lines in the "below" and "above" modes (default 10); older lines
        %   are dropped.
        %
        %   displayText(___, fontSize, fontColor) sets the font size (default
        %   16) and color (default [1 1 1]). These apply when the label is
        %   first created.
        %
        % See also phx.Logger, phx.extra.Viewer

            arguments
                obj
                text (:, 1) string
                mode {mustBeMember(mode, ["replace", "replacelast", "below", "above"])} = "replace"
                maxLines (1, 1) double = 10
                fontSize = 16
                fontColor = [1 1 1]
            end
            
            % Create the label if it does not exist
            if isempty(obj.HUD)
                if obj.Axes.Parent == obj.Figure
                    posInFig = [20 20 1 1];
                else
                    posInFig = getpixelposition(obj.Axes, true);
                    posInFig(3:4) = [1 1];
                end
                obj.HUD = uilabel(obj.Figure, "Text", "", "Position", posInFig, "FontSize", fontSize, "FontName", "Consolas", "FontColor", fontColor, "VerticalAlignment", "bottom");
            end

            % Update text
            switch mode
                case "replace"
                    if text == ""
                        delete(obj.HUD);
                        obj.HUD = [];
                        return
                    end
                case "replacelast"
                    text = vertcat(obj.HUD.Text(1:end-1, :), text);
                case "below"
                    text = vertcat(obj.HUD.Text, text);
                    text = text(max(end - maxLines + 1, 1):end);
                case "above"
                    text = vertcat(text, obj.HUD.Text);
                    text = text(1:min(maxLines, end));
            end

            % Show the text and size the label to it
            obj.HUD.Text = text;
            r = numel(text);
            c = max(strlength(text));
            obj.HUD.Position(3:4) = [c*0.6 r*1.25]*fontSize;
        end
    end

    methods (Access = private)
        function navBtnDown(obj, source, event)
            % Navigate only when the cursor is inside the axes
            if obj.RestrictedNavigation
                cp = event.Point;
                ar = getpixelposition(obj.Axes, true);
                ar(3:4) = ar(3:4) + ar(1:2);
                if cp(1) < ar(1) || cp(1) > ar(3) || cp(2) < ar(2) || cp(2) > ar(4)
                    return
                end
            end

            % Store hit data
            obj.LastIntersectionPoint = event.IntersectionPoint;
            obj.LastHitPoint = event.Point;
            obj.LastHitObject = event.HitObject;

            % Find current phx.Body object
            if isa(event.HitObject.Parent, 'matlab.graphics.primitive.Transform')
                obj.DragAxis = [];
                if event.HitObject.Parent.Tag == "phx_edit"
                    body = getappdata(event.HitObject.Parent.Parent, 'phxObject');
                    a = event.HitObject.VertexData(:, 2)';
                    s = max(a);
                    if s > 0 % s = 0 for a degenerate gizmo, leave DragAxis empty
                        obj.DragAxis = a/s;
                    end
                else
                    body = getappdata(event.HitObject.Parent, 'phxObject');
                end
            else
                body = [];
            end
            % Only a phx.Body is selected and moved; other hit objects (soft
            % and flexible bodies) get only the context menu
            if ~isa(body, 'phx.Body')
                body = [];
            end

            % Perform actions by a mouse button
            onSelected = ~isempty(obj.SelectedBody) && isequal(obj.SelectedBody, body);
            switch obj.Figure.SelectionType
                case 'open'
                    % double click
                    if ~isempty(body)
                        if isempty(body.OnDoubleClickFcn)
                            if onSelected
                                obj.deselect;
                            else
                                obj.select(body);
                            end
                        else
                            switch class(body.OnDoubleClickFcn)
                                case "function_handle"
                                    body.OnDoubleClickFcn(body, event);
                                case "string"
                                    eval(body.OnDoubleClickFcn);
                            end
                        end
                    end
                case 'normal'
                    % left button
                    if onSelected
                        obj.NavMode = "movebody";
                        obj.DragOffset = body.Position - obj.LastIntersectionPoint;
                    else
                        obj.NavMode = "pan";
                    end
                case 'alt'
                    % right button
                    obj.ContextMenu.open(event.Point(1), event.Point(2));
                case 'extend'
                    % middle button (or left+shift)
                    if onSelected
                        obj.NavMode = "rotatebody";
                    else
                        obj.NavMode = "orbit";
                    end
            end

            obj.Triad.Matrix(13:15) = obj.CameraPosition; % park the triad at the camera, unseen, until the view moves
            obj.Triad.Visible = "on";
        end

        function navBtnUp(obj, source, event)
            obj.NavMode = "none";
            obj.Triad.Visible = "off";
        end

        function navMotion(obj, source, event)
            % Track the 3D point under the cursor; navigate while a button
            % is held
            obj.CursorPoint = event.IntersectionPoint;
            if obj.NavMode ~= "none"
                obj.navBtnMotion(source, event);
            end
        end

        function navBtnMotion(obj, source, event)
            dp = obj.LastHitPoint - event.Point;
            switch obj.NavMode
                case "pan"
                    obj.panCamera(dp*0.002);
                case "orbit"
                    dp = dp*0.004;
                    if obj.LastHitObject == obj.SkySphere.Children(1) || any(isnan(obj.LastIntersectionPoint))
                        C = [0 0 0];
                    else
                        C = obj.LastIntersectionPoint;
                    end
                    t = obj.CameraTarget;
                    p = obj.CameraPosition;
                    xa = cross(obj.Axes.CameraUpVector, (t - p));
                    M = makehgtform("zrotate", -dp(1), "axisrotate", xa, -dp(2));
                    obj.CameraTarget = C + (t - C)*M(1:3, 1:3);
                    obj.CameraPosition = C + (p - C)*M(1:3, 1:3);
                case "movebody"
                    % Keep the grabbed point under the cursor ray: on the
                    % horizontal plane through it, or on the grabbed axis
                    cp = obj.Axes.CurrentPoint;
                    ray = cp(2, :) - cp(1, :);
                    g0 = obj.LastIntersectionPoint;
                    if isempty(obj.DragAxis)
                        g = cp(1, :) + (g0(3) - cp(1, 3))/ray(3)*ray;
                    else
                        % Point of the axis line closest to the ray
                        u = obj.DragAxis*obj.SelectedBody.Orientation';
                        u = u/norm(u);
                        w = g0 - cp(1, :);
                        b = dot(u, ray);
                        c = dot(ray, ray);
                        g = g0 + (b*dot(ray, w) - c*dot(u, w))/(c - b^2)*u;
                    end
                    pc = obj.CameraPosition;
                    if ~all(isfinite(g)) || dot(g - pc, obj.CameraTarget - pc) <= 0 || ...
                            norm(g - pc) > norm(pc)*obj.SkySphereSize
                        return % behind the camera or beyond the sky
                    end
                    p = g + obj.DragOffset;
                    if isempty(obj.DragAxis)
                        p(3) = obj.SelectedBody.Position(3);
                    end
                    obj.SelectedBody.Position = p;
                case "rotatebody"
                    if isempty(obj.DragAxis)
                        a = [0 0 1];
                    else
                        a = obj.DragAxis;
                    end
                    m = makehgtform("axisrotate", a, -dp(1)*0.01);
                    obj.SelectedBody.Orientation = obj.SelectedBody.Orientation*m(1:3, 1:3);
            end
            obj.LastHitPoint = event.Point;
        end

        function panCamera(obj, angles)
            % Turn the camera target around the camera position: angles(1)
            % about the world Z axis, angles(2) up or down (in radians)
            v = obj.CameraTarget - obj.CameraPosition;
            xa = cross(obj.Axes.CameraUpVector, v);
            M = makehgtform("zrotate", angles(1), "axisrotate", xa, angles(2));
            obj.CameraTarget = obj.CameraPosition + v*M(1:3, 1:3);
        end

        function navScrollWheel(obj, source, event)
            if obj.Shift
                if event.VerticalScrollCount > 0
                    obj.Axes.CameraViewAngle = min(obj.Axes.CameraViewAngle + 5, 90);
                else
                    obj.Axes.CameraViewAngle = max(obj.Axes.CameraViewAngle - 5, 5);
                end
            else
                p = obj.CameraPosition;
                t = obj.CameraTarget;
                dp = p - t;
                if any(isnan(obj.CursorPoint))
                    do = -t;
                else
                    do = obj.CursorPoint - t;
                end

                if event.VerticalScrollCount > 0
                    obj.CameraPosition = p + dp*0.1 - do*0.1;
                    obj.CameraTarget = t - do*0.1;
                else
                    obj.CameraPosition = p - dp*0.1 + do*0.1;
                    obj.CameraTarget = t + do*0.1;
                end
                obj.Axes.CameraUpVector = [0 0 1];
            end
        end

        function navKeyPress(obj, source, event)
            switch event.Key
                case 'leftarrow'
                    obj.PressedKeys([1 2]) = [1 0];
                case 'rightarrow'
                    obj.PressedKeys([1 2]) = [0 1];
                case 'uparrow'
                    obj.PressedKeys([3 4]) = [1 0];
                case 'downarrow'
                    obj.PressedKeys([3 4]) = [0 1];
                case 'w'
                    obj.PressedKeys([5 6]) = [1 0];
                case 's'
                    obj.PressedKeys([5 6]) = [0 1];
                case 'a'
                    obj.PressedKeys([7 8]) = [1 0];
                case 'd'
                    obj.PressedKeys([7 8]) = [0 1];
                case 'shift'
                    obj.Shift = true;
                case 'f1'
                    uialert(obj.Figure, evalc("help phx.extra.Viewer"), "Help", "Icon", "info", "Interpreter", "html");
                case 'f2'
                    switch obj.Lighting
                        case "headlight"
                            obj.Lighting = "studio";
                        case "studio"
                            obj.Lighting = "none";
                        case "none"
                            obj.Lighting = "headlight";
                    end
                case 'f3'
                    switch obj.ViewMode
                        case "texture"
                            obj.ViewMode = "axis";
                        case "axis"
                            obj.ViewMode = "plain";
                        case "plain"
                            obj.ViewMode = "texture";
                    end
                case 'f5'
                    if strcmp(obj.FreerunTimer.Running, 'off')
                        obj.FreerunSim = phx.Simulation(obj.Axes);
                        obj.FreerunTimer.start;
                    else
                        obj.FreerunTimer.stop;
                        delete(obj.FreerunSim);
                        obj.FreerunSim = [];
                        obj.displayText("");
                    end
                case 'home'
                    obj.basicView("home");
                case 'pageup'
                    obj.basicView("next");
                case 'pagedown'
                    obj.basicView("previous");
                otherwise
                    return
            end

            if (obj.ArrowsEnable || obj.WASDEnable) && any(obj.PressedKeys) && strcmp(obj.AnimationTimer.Running, 'off')
                obj.AnimationTimer.start;
            end
        end

        function navKeyRelease(obj, source, event)
            switch event.Key
               case 'leftarrow'
                    obj.PressedKeys(1) = 0;
                case 'rightarrow'
                    obj.PressedKeys(2) = 0;
                case 'uparrow'
                    obj.PressedKeys(3) = 0;
                case 'downarrow'
                    obj.PressedKeys(4) = 0;
                case 'w'
                    obj.PressedKeys(5) = 0;
                case 's'
                    obj.PressedKeys(6) = 0;
                case 'a'
                    obj.PressedKeys(7) = 0;
                case 'd'
                    obj.PressedKeys(8) = 0;
                case 'shift'
                    obj.Shift = false;
            end
        end

        function animatedNavigation(obj, ~, ~)
            if ~any(obj.PressedKeys)
                obj.AnimationTimer.stop;
                return
            end

            oz = obj.PressedKeys(1) - obj.PressedKeys(2);
            oy = obj.PressedKeys(3) - obj.PressedKeys(4);
            mf = obj.PressedKeys(5) - obj.PressedKeys(6);
            ms = obj.PressedKeys(7) - obj.PressedKeys(8);
            if obj.ArrowsEnable && (oz ~= 0 || oy ~= 0)
                obj.panCamera(deg2rad([-oz oy]*2));
            end
            if obj.WASDEnable && (mf ~= 0 || ms ~= 0)
                d = (obj.CameraTarget - obj.CameraPosition);
                dpf = d*mf*0.02;
                dps = cross(obj.Axes.CameraUpVector, d)*ms*0.02;
                obj.CameraTarget = obj.CameraTarget+dpf+dps;
                obj.CameraPosition = obj.CameraPosition+dpf+dps;
            end
        end

        function freeRun(obj, ~, ~)
            stepSize = obj.FreeRunStep;
            obj.FreerunSim.step(stepSize, round(stepSize*100), 0);   % the timer redraws once MATLAB is idle
            obj.displayText(sprintf("▶ Free run: %0.2f", obj.FreerunSim.Time));

            dt = toc(obj.FreeRunPrevTime);
            obj.FreeRunPrevTime = tic;

            per = max(stepSize - dt*obj.FreeRunSpeed, 0);

            pause(per);
        end

        function menuLookAt(obj, source, event)
            p1 = obj.CameraTarget;
            p2 = obj.LastIntersectionPoint;
            for i = 0:0.05:1
                obj.CameraTarget = p1 + (p2 - p1)*i;
                obj.Axes.CameraUpVector = [0 0 1];
                drawnow;
            end
        end

        function menuSnapshot(obj, source, event)
            copygraphics(obj.Axes);
            uialert(obj.Figure, "The snapshot has been copied to the clipboard.", source.Text, "Icon", "success");
        end

        function menuCamera(obj, source, event)
            txt = ["Camera target: "+mat2str(round(obj.CameraTarget, 2)); "Camera position: "+mat2str(round(obj.CameraPosition, 2))];
            uialert(obj.Figure, txt, source.Text, "Icon", "info");
        end

        function menuChangeColor(obj, source, event)
            ph = phx.internal.PrimitiveHelper(obj.LastHitObject);
            app = phx.internal.MaterialApp(ph);
            uiwait(app.UIFigure);
        end

        function menuChangeTexture(obj, source, event)
            [file, path] = uigetfile("*.jpg;*.jpeg;*.png");
            if ischar(file)
                obj.Texture = fullfile(path, file);
                obj.SkySphere.Visible = true;
            end
        end

        function menuInfo(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, 'phxObject');
            if ~isa(phxObj, 'phx.base.Object')
                return
            end

            txt = ["Object structure"; string(strsplit(evalc("phxObj.dispStructure"), newline))'];
            uialert(obj.Figure, txt, source.Text, "Icon", "info");
        end

        function menuProps(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, "phxObject");
            if ~isempty(phxObj)
                inspect(phxObj);
            end
        end

        function menuExpose(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, "phxObject");
            if ~isempty(phxObj)
                varName = matlab.lang.makeValidName(class(phxObj));
                assignin("base", varName, phxObj);
            end
        end

        function menuAdditionalCenter(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, "phxObject");
            if ~isempty(phxObj)
                phxObj.guide("center", "switch");
            end
        end

        function menuAdditionalCoordSys(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, "phxObject");
            if ~isempty(phxObj)
                phxObj.guide("system", "switch");
            end
        end

        function menuAdditionalConvHull(obj, source, event)
            phxObj = getappdata(obj.LastHitObject.Parent, "phxObject");
            if ~isempty(phxObj)
                phxObj.guide("hull", "switch");
            end
        end

        function menuLoad(obj, source, event)
            [file, folder] = uigetfile("*.mat", source.Text);
            if ischar(file)
                obj.cla;
                sim = phx.Simulation(fullfile(folder, file));
                sim.propagate("ParentAxes", obj.Axes);
                delete(sim);
            end
        end

        function menuSave(obj, source, event)
            [file, folder] = uiputfile("*.mat", source.Text, "model.mat");
            if ischar(file)
                % One variable per class, named after it (Body, Particles, ...)
                scene = struct();
                for found = phx.Simulation.findTopLevel(obj.Axes)
                    type = class(found{1});
                    name = regexprep(type, ".*\.", "");
                    if isfield(scene, name) && ~strcmp(class(scene.(name)), type)
                        name = strrep(type, ".", "_"); % same name in another namespace
                    end
                    if isfield(scene, name)
                        scene.(name)(end + 1) = found{1};
                    else
                        scene.(name) = found{1};
                    end
                end
                save(fullfile(folder, file), "-struct", "scene");
            end
        end
    end

    methods (Access = private)
        function notifySelection(obj)
            if ~isempty(obj.SelectionChangedFcn)
                feval(obj.SelectionChangedFcn, obj);
            end
        end

        function axesDeleted(obj, evn, data)
            delete(obj);
        end
    end

end