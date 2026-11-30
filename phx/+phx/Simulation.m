classdef Simulation < phx.base.Object
%phx.Simulation Scene root that steps the physics engine
%
%   Simulation is the topmost object in the hierarchy of the physical
%   scene.
%
%   phx.Simulation() creates a simulation of all objects in the current axes.
%
%   phx.Simulation(source) creates a simulation of the top-level objects
%   of the source (axes, MAT file name, structure, or an array or cell
%   array of objects) and the objects attached to them.
%
%   phx.Simulation(___, Name, Value, ...) creates a simulation and sets
%   property values according to the given name-value pairs.
%
%   See also phx.Body

%   Copyright 2026 HUMUSOFT s.r.o.
%   SPDX-License-Identifier: LicenseRef-PHX-Preview-1.0
%   Licensed under the PHX Preview License v1.0; see LICENSE and NOTICE.
%   ^..^

%#ok<*INUSD> OK to see the full list of arguments for callbacks
%#ok<*MCSUP> OK to access other properties in setters

    properties (Access = private)
        % Execution pipelines
        EPCompute % compute only
        EPComplete % compute and redraw

        % Nesting depth of holdPipelines
        PipelineHold = 0

        % DiagnosticInfo as a number (0 off, 1 warnings, 2 summary, 3 detailed),
        % checked after every step
        DiagnosticLevel = 0
    end

    properties (Access = private, Transient)
        % Diagnostics: the warnings already issued, and the objects the engine
        % names by handle (built on first need, dropped with the pipelines)
        DiagnosticWarned = strings(1, 0)
        DiagnosticObjects = []
        % The next step is the first of a new or changed scene: its
        % penetrations are bodies placed inside each other (initialOverlap)
        DiagnosticNewScene = true
        % Bodies placed inside each other are still being pushed apart: no
        % deepPenetration warning until the penetration falls below the limit
        DiagnosticOverlapping = false
        % Diagnostics of the last call of step (getDiagnosticReport)
        DiagnosticReport = []
    end

    properties (Access = private, Transient)
        % Pacing anchor: tic at the anchor (0 = not anchored) and the
        % simulation time at the same moment
        PacingClock = uint64(0)
        PacingTime = 0

        % Adaptive redraw: tic at the start of the last redraw and
        % whether the next one has to wait for the renderer (set when the
        % pipelines are built before the simulation starts, so the new scene
        % reaches the screen before the redraws start to be skipped)
        RedrawClock = uint64(0)
        RedrawSync = true

        % Adaptive redraw: how long the last redraw took (graphics update and
        % flush, without the pacing wait), the wall time and the number of
        % substeps of the last call of step, and the simulation time of the
        % last drawn frame
        RedrawDuration = 0
        StepDuration = 0
        StepSubsteps = 0
        RedrawSimTime = -Inf
    end

    properties (Constant, Access = private)
        % Shortest interval between figure updates in the adaptive redraw mode;
        % the renderer shows at most one frame per display refresh anyway
        AdaptiveRedrawInterval = 1/60

        % In the adaptive redraw mode a redraw also waits this many durations of
        % the previous one, so expensive redraws take at most half of the time
        AdaptiveRedrawRatio = 2

        % Lateness (s of real time) that pacing still makes up; pause oversleeps
        % short waits by up to a timer tick (~15 ms on Windows)
        PacingTolerance = 0.1

        % Limits of the diagnostic warnings, as fractions of
        % EngineSettings.LengthScale. The residuals have no warning: a scene
        % that fails shows it in the gaps and penetrations, while joints held
        % against motor or friction limits keep a residual that neither more
        % iterations nor a smaller step remove. A body passes through thin
        % parts only from about one LengthScale per step.
        DiagnosticPenetration = 0.1
        DiagnosticJointGap = 0.05
        DiagnosticTravel = 0.5

        % Largest rotation of a body in one step (rad), independent of
        % LengthScale: the engine's second-order corrections of joints and
        % curved contacts lose accuracy as the square of the rotation per
        % step, and those of joints are capped at this angle
        DiagnosticTurn = 0.5
    end

    properties (SetAccess = private)
        % Simulation time
        Time = 0
    end

    properties
        % Figure update mode
        %   adaptive - redraws as often as the renderer and the cost of a redraw
        %     allow (a redraw coming too soon is skipped), UI callbacks are
        %     processed; the graphics are brought up to date at the end of
        %     every step
        %   full - every requested redraw is drawn and waited for, UI callbacks
        %     are processed (exact frames, e.g. for recording)
        %   performance - every requested redraw is sent without waiting, the
        %     figure does not react during a step (predictable cost, e.g. for
        %     benchmarks)
        %   none - no screen update, the figure is refreshed once MATLAB is idle
        RedrawMode {mustBeMember(RedrawMode, ["adaptive", "full", "performance", "none"])} = "adaptive"

        % Exclude all initially invisible objects from rendering
        ExcludeInvisible (1, 1) logical = true

        % Turn off visibility for all objects that become invalid during the simulation
        HideInvalid (1, 1) logical = false

        % Maximum ratio of simulation time to real time (Inf = unpaced)
        %   Checked at every requested redraw and at the end of each step. A
        %   delay of up to 0.1 s is made up; a simulation later than that
        %   continues from there and never catches up.
        PacingRate (1, 1) double {mustBePositive} = Inf

        % Longest stretch of simulation time without a frame (s), adaptive mode
        %   While the simulation runs ahead of real time, the adaptive redraw
        %   mode still draws a frame at least this often in simulation time,
        %   so a light scene is seen moving instead of jumping to its end.
        %   Raise it for long time scales; Inf turns the rule off.
        FrameSpacing (1, 1) double {mustBePositive} = 1/20

        % Global gravitational acceleration
        Gravity (1, 3) double = [0 0 -9.81]

        % Initial settings of the physics engine, a phx.engine.Settings
        % object ([] = defaults)
        EngineSettings = []

        % Diagnostic information on the accuracy of the engine, after every step
        %   off - nothing is collected, at no cost (default)
        %   warnings - a warning when a step looks untrustworthy, each kind once
        %     per simulation: bodies placed inside each other
        %     (phx:Simulation:initialOverlap) or sinking deep into each other
        %     later (deepPenetration), a joint pulled apart (jointGap), a body
        %     that moves a large part of LengthScale in one step (fastBody) or
        %     turns more than 0.5 rad in one step (fastTurn), NaN or Inf
        %     (nonfinite). The penetration warnings look at rigid
        %     contacts only: a compliant contact (Body.ContactStiffness) sinks
        %     by design.
        %   summary - the warnings, and one line per call of step
        %   detailed - the warnings, and a few lines per call of step that also
        %     name the bodies and joints concerned
        %   getDiagnosticReport returns the numbers of the last call. Collecting
        %   them costs a few per cent of the engine time.
        DiagnosticInfo {mustBeMember(DiagnosticInfo, ["off", "warnings", "summary", "detailed"])} = "off"
    end

    methods
        function obj = Simulation(Children, Options)
            arguments
                Children = gca
                Options.?phx.Simulation
            end

            % Pipeline order of this class
            obj.SimulationOrder = "after";
            obj.RedrawOrder = "none";

            % Process input arguments
            phx.internal.applyArguments(Options, obj);
            if ~isempty(Children)
                obj.addObjects(Children);
            end
        end

        function bodies = addObjects(obj, simObjects)
        %addObjects Adds top-level objects and all attached objects.
        %
        %   addObjects adds the objects to the simulation and rebuilds its
        %   execution pipelines. A top-level object is one that no other
        %   object owns, such as a phx.Body: everything attached to it
        %   (joints, springs, sensors) comes along as its child. Soft
        %   bodies, flexible bodies and particle groups are top-level
        %   objects too.
        %
        %   addObjects(axes) adds all top-level objects drawn in the given axes.
        %
        %   addObjects(fileName) adds all top-level objects in the given MAT file.
        %
        %   addObjects(objects) adds the objects of the given array or cell
        %   array; an object owned by another one is an error.
        %
        %   addObjects(structure) adds the top-level objects among the fields
        %   of the given structure; other fields are left out.
        %
        %   bodies = addObjects(___) returns the added objects for further
        %   manipulation.
        %
        % See also phx.Simulation, phx.Body

            bodies = {};
            if isa(simObjects, 'matlab.graphics.axis.Axes') || isa(simObjects, 'matlab.ui.control.UIAxes')
                obj.Children = addParent(phx.Simulation.findTopLevel(simObjects), obj);
                bodies = obj.Children;
            elseif ischar(simObjects) || isstring(simObjects)
                bodies = obj.addObjects(load(simObjects));
            elseif isstruct(simObjects)
                % Fields holding anything else, such as joints or settings, are left out
                for field = fieldnames(simObjects)'
                    value = simObjects.(field{1});
                    if isa(value, 'phx.base.Object')
                        bodies = [bodies num2cell(value(arrayfun(@phx.Simulation.isTopLevel, value)))]; %#ok<AGROW> unknown count
                    end
                end
                bodies = obj.addObjects(bodies);
            elseif iscell(simObjects) || isa(simObjects, 'phx.base.Object')
                if ~iscell(simObjects)
                    simObjects = num2cell(simObjects);
                end
                for i = 1:numel(simObjects)
                    mustBeA(simObjects{i}, "phx.base.Object");
                    if ~phx.Simulation.isTopLevel(simObjects{i})
                        error("phx:Simulation:notTopLevel", ...
                            "A %s belongs to another object; add the object it belongs to instead.", class(simObjects{i}));
                    end
                end
                bodies = addParent(simObjects, obj);
                bodies = bodies(:)'; % ensure row format
                obj.Children = [obj.Children bodies];
            else
                error("phx:Simulation:unsupportedSource", "Unsupported source type '%s'.", class(simObjects));
            end

            obj.updatePipelines;
        end

        function dispPipelines(obj)
        %dispPipelines Displays execution pipelines.
        %
        %   dispPipelines(simulation)
        %
        % See also phx.Simulation.dispStructure

            disp(" ");
            disp("    Compute pipeline:");
            for i = 1:numel(obj.EPCompute)
                disp("    "+i+" - "+func2str(obj.EPCompute(i).Function)+": "+numel(obj.EPCompute(i).Objects)+" object(s)");
            end
            disp(" ");
            disp("    Compute & redraw pipeline:");
            for i = 1:numel(obj.EPComplete)
                disp("    "+i+" - "+func2str(obj.EPComplete(i).Function)+": "+numel(obj.EPComplete(i).Objects)+" object(s)");
            end
            disp(" ");
        end

        function step(obj, interval, substeps, redrawStep)
        %step Performs one or more simulation steps.
        %
        %   step(simulation) advances the simulation by 0.01 s in one step.
        %
        %   step(simulation, interval) simulates the entire interval as one
        %   step and redraws the view.
        %
        %   step(simulation, interval, substeps) divides the interval into the
        %   given number of substeps. The adaptive redraw mode redraws as often
        %   as the renderer and the cost of a redraw allow, the full and
        %   performance modes on every substep.
        %
        %   step(simulation, interval, substeps, redrawStep) requests a redraw
        %   on every redrawStep-th substep (the adaptive mode treats any
        %   positive value alike). With 0 the graphics are only brought up to
        %   date at the end of the step, without a redraw; with -1 they are
        %   not touched at all (headless runs).
        %
        % See also phx.Simulation

            arguments
                obj 
                interval (1, 1) double = 0.01
                substeps (1, 1) double = 1
                redrawStep (1, 1) double = 1
            end

            dt = interval/substeps;
            time = obj.Time;
            world = obj.ObjectHandle;
            epCompute = obj.EPCompute;
            epComplete = obj.EPComplete;
            paced = obj.PacingRate < Inf;
            if paced && obj.PacingClock == 0
                obj.PacingClock = tic;
                obj.PacingTime = time;
            end
            adaptive = obj.RedrawMode == "adaptive";
            if adaptive
                % As often as the renderer and the redraw cost allow
                stepClock = tic;
                redrawStep = min(redrawStep, 1);
            end

            % Diagnostics of the first step of a new scene, read on their own
            firstDiagnostics = [];
            checkFirst = obj.DiagnosticLevel > 0 && obj.DiagnosticNewScene;
            obj.DiagnosticNewScene = false;

            % Simulation steps
            for s = 1:substeps
                % A redraw requested by redrawStep; the adaptive mode may skip it
                requested = redrawStep > 0 && mod(s, redrawStep) == 0;
                animate = requested;
                if animate && adaptive && ~obj.RedrawSync
                    % Skipped when too soon, unless the simulation has run ahead
                    % of real time, even counting the redraw, by a whole frame
                    % spacing; also when the end of the step comes within a
                    % frame. The last substep updates the graphics anyway.
                    wallSince = toc(obj.RedrawClock);
                    simSince = time + dt - obj.RedrawSimTime;
                    tooSoon = wallSince < max(obj.AdaptiveRedrawInterval, obj.AdaptiveRedrawRatio*obj.RedrawDuration) ...
                        && (simSince < obj.FrameSpacing || simSince <= wallSince + obj.RedrawDuration);
                    endNear = false;
                    done = s - 1 + obj.StepSubsteps;
                    if ~tooSoon && s < substeps && done > 0
                        % The time left goes by the mean substep of this call
                        % so far pooled with the previous call: a long call
                        % soon outweighs a short one before it, and a single
                        % substep overslept by the pacing wait does not throw
                        % the estimate off
                        endNear = (toc(stepClock) + obj.StepDuration)/done*(substeps - s) < obj.AdaptiveRedrawInterval;
                    end
                    animate = ~tooSoon && ~endNear;
                end
                if animate && adaptive
                    obj.RedrawClock = tic; % interval measured from the start of one redraw to the next
                    obj.RedrawSimTime = time + dt;
                end

                if animate || (s == substeps && redrawStep >= 0)
                    for p = 1:numel(epComplete)
                        epComplete(p).Function(epComplete(p).Objects, dt, time, world);
                    end
                    if animate && adaptive
                        viewTime = toc(obj.RedrawClock);
                    end
                else
                    for p = 1:numel(epCompute)
                        epCompute(p).Function(epCompute(p).Objects, dt, time, world);
                    end
                end

                time = time + dt;
                if checkFirst && s == 1
                    firstDiagnostics = phxEngine('get', world, uint64(0), 'diagnostics');
                end

                % Pacing is checked at every requested redraw, also at one the
                % adaptive mode skips, or the simulation would run ahead until
                % the next drawn frame and then sleep it off in one go; and at
                % the end of the step
                if paced && (requested || s == substeps)
                    obj.pace(time);
                end

                if animate
                    switch obj.RedrawMode
                        case "performance"
                            matlab.graphics.internal.drawnow.startUpdate;
                        case "full"
                            drawnow;
                        case "adaptive"
                            if obj.RedrawSync
                                drawnow; % wait until the renderer has the (new) scene
                                obj.RedrawSync = false;
                                obj.RedrawClock = tic;
                                obj.RedrawDuration = viewTime;
                            else
                                flushClock = tic;
                                pause(0); % sends the update
                                pause(0); % nothing left to update: runs the pending UI callbacks
                                obj.RedrawDuration = viewTime + toc(flushClock);
                            end
                    end
                end
            end

            obj.Time = obj.Time + interval;
            if adaptive
                obj.StepDuration = toc(stepClock);
                obj.StepSubsteps = substeps;
            end
            if obj.DiagnosticLevel > 0
                obj.reportDiagnostics(dt, firstDiagnostics);
            end
        end

        function report = getDiagnosticReport(obj)
        %getDiagnosticReport Returns the diagnostics of the last call of step.
        %
        %   report = getDiagnosticReport(simulation) returns the numbers that
        %   DiagnosticInfo collects, as a struct with the fields
        %     Time - simulation time at the end of the call (s)
        %     Steps - number of engine steps in the call
        %     StepTime, MaxStepTime - mean and longest wall time of an engine
        %       step (s)
        %     ActiveBodies - number of bodies awake
        %     Islands, SplitIslands - simulation islands per step, and how many
        %       of them were split for parallel solving
        %     Iterations, MaxIterations - velocity iterations per island, mean
        %       and most
        %     JointIslandsAtCap, ContactIslandsAtCap - islands that ran to
        %       their cap without meeting their tolerances: those holding a
        %       joint, spring or rope (cap JointIterations, or
        %       ContactIterations for springs and ropes alone) and those of
        %       contacts only (cap ContactIterations); summed over the steps
        %     JointResidual, ContactResidual - the largest velocity change one
        %       joint or contact still made to a body in the last iteration,
        %       relative to what the joints and contacts changed that body's
        %       velocity in the step; the quantity of JointTolerance and
        %       ContactTolerance of phx.engine.Settings
        %     Penetration, PenetratingBodies - deepest penetration of a rigid
        %       contact (m) and the two bodies concerned
        %     CompliantPenetration, CompliantBodies - deepest penetration of a
        %       compliant contact (Body.ContactStiffness), m, and its two
        %       bodies: the deflection of its spring, F/k, which the
        %       penetration warnings leave out
        %     JointGap, GapJoint - widest joint gap (m) and the joint concerned
        %     MaxSpeed, FastestBody - highest speed (m/s) and its body
        %     MaxAngularSpeed, FastestTurningBody - highest angular speed
        %       (rad/s) and its body
        %     NonfiniteSteps, NonfiniteBody - steps with NaN or Inf, and a body
        %       concerned
        %     Warnings - identifiers of the limits exceeded in this call
        %   The report is empty while DiagnosticInfo is off and before the
        %   first step.
        %
        % See also phx.Simulation.step

            report = obj.DiagnosticReport;
        end

        function set.DiagnosticInfo(obj, value)
            obj.DiagnosticInfo = value;
            obj.DiagnosticLevel = find(value == ["off", "warnings", "summary", "detailed"]) - 1;
            obj.DiagnosticWarned = strings(1, 0);
            obj.DiagnosticReport = [];
            if ~isempty(obj.ObjectHandle)
                phxEngine('set', obj.ObjectHandle, uint64(0), 'settings', struct('diagnostics', obj.DiagnosticLevel > 0));
            end
        end

        function set.PacingRate(obj, value)
            obj.PacingRate = value;
            obj.PacingClock = uint64(0);
        end

        function set.Gravity(obj, value)
            obj.Gravity = value;
            if ~isempty(obj.ObjectHandle)
                phxEngine('set', obj.ObjectHandle, uint64(0), 'gravity', value);
            end
        end
    end

    methods (Access = private)
        function addPipelineEntries(obj, simObjects, classes, mask, hook, alsoCompute)
        %addPipelineEntries Appends one pipeline entry per class in the mask.
        %
        %   The objects picked by mask are grouped by class, in first-seen
        %   order, and each group becomes a struct(Function, Objects) whose
        %   Function is that class's static hook. With alsoCompute the entry
        %   goes into both pipelines, otherwise only into the redraw one.

            picked = classes(mask);
            if isempty(picked)
                return
            end
            children = simObjects(mask);
            uClasses = unique(picked, "stable");
            for i = 1:numel(uClasses)
                entry = struct("Function", str2func(uClasses(i)+"."+hook), ...
                    "Objects", {children(picked == uClasses(i))});
                if alsoCompute
                    obj.EPCompute(end + 1) = entry;
                end
                obj.EPComplete(end + 1) = entry;
            end
        end

        function pace(obj, time)
        %pace Waits until the simulation time is due in real time.
        %
        %   The anchor stays fixed while the simulation is at most
        %   PacingTolerance late, so an oversleep of pause (a short wait can
        %   last a whole timer tick) is made up by the next calls not waiting.
        %   A simulation that is later than that is re-anchored at the current
        %   moment instead of catching up, so it never races to make up a long
        %   stall.

            wait = (time - obj.PacingTime)/obj.PacingRate - toc(obj.PacingClock);
            if wait > 0
                pause(wait);
            elseif wait < -obj.PacingTolerance
                obj.PacingClock = tic;
                obj.PacingTime = time;
            end
        end

        function reportDiagnostics(obj, dt, first)
        %reportDiagnostics Reads the diagnostics of the steps just taken and reports them.
        %
        %   Stores the report of getDiagnosticReport, issues the warnings of the limits exceeded
        %   (each identifier once per simulation) and prints the summary or
        %   detailed lines that DiagnosticInfo asks for. first holds the
        %   diagnostics of the first step of a new scene, read on their own
        %   ([] otherwise): its penetration is an initial overlap.

            later = phxEngine('get', obj.ObjectHandle, uint64(0), 'diagnostics');
            if isempty(later) && isempty(first)
                return
            end
            D = phx.Simulation.mergeDiagnostics(first, later);
            if D.steps == 0
                return
            end
            if ~isfield(D, "compliantpenetration")
                % An engine without compliant contacts (before protocol 2 step Y)
                D.compliantpenetration = 0;
                D.compliantbodies = zeros(1, 0, "uint64");
            end
            scale = 1;
            if ~isempty(obj.EngineSettings)
                scale = obj.EngineSettings.LengthScale;
            end
            R = struct("Time", obj.Time, "Steps", D.steps, "StepTime", D.time/D.steps, ...
                "MaxStepTime", D.maxsteptime, "ActiveBodies", D.activebodies, ...
                "Islands", D.islands/D.steps, "SplitIslands", D.splitislands/D.steps, ...
                "Iterations", D.iterations/max(D.islands, 1), "MaxIterations", D.maxiterations, ...
                "JointIslandsAtCap", D.jointislandsatcap, "ContactIslandsAtCap", D.contactislandsatcap, ...
                "JointResidual", D.residualjoints, "ContactResidual", D.residualcontacts, ...
                "Penetration", D.penetration, "PenetratingBodies", {obj.diagnosticObjects(D.penetrationbodies)}, ...
                "CompliantPenetration", D.compliantpenetration, "CompliantBodies", {obj.diagnosticObjects(D.compliantbodies)}, ...
                "JointGap", D.jointgap, "GapJoint", {obj.diagnosticObjects(D.gapjoint)}, ...
                "MaxSpeed", D.speed, "FastestBody", {obj.diagnosticObjects(D.fastestbody)}, ...
                "MaxAngularSpeed", D.angularspeed, "FastestTurningBody", {obj.diagnosticObjects(D.fastestturningbody)}, ...
                "NonfiniteSteps", D.nonfinite, "NonfiniteBody", {obj.diagnosticObjects(D.nonfinitebody)}, ...
                "Warnings", strings(1, 0));

            % Penetrations: of the first step of a new scene (bodies placed
            % inside each other) and of the steps after it
            overlap = 0; overlapBodies = {};
            if ~isempty(first) && first.steps > 0
                overlap = first.penetration;
                overlapBodies = obj.diagnosticObjects(first.penetrationbodies);
            end
            sink = 0; sinkBodies = {};
            if ~isempty(later) && later.steps > 0
                sink = later.penetration;
                sinkBodies = obj.diagnosticObjects(later.penetrationbodies);
            end
            placedInside = overlap > obj.DiagnosticPenetration*scale;
            deep = sink > obj.DiagnosticPenetration*scale;
            if placedInside
                obj.DiagnosticOverlapping = true;
            elseif ~deep
                obj.DiagnosticOverlapping = false;   % the overlap is resolved
            end

            % Limits: identifier, exceeded, message. A scene built with bodies
            % inside each other takes some steps to push them apart; those steps
            % do not warn of deep penetration as well.
            checks = {
                "nonfinite", R.NonfiniteSteps > 0, ...
                    sprintf("A body reached a NaN or Inf pose or velocity (%s): the simulation has failed; reduce the step.", ...
                    obj.describe(R.NonfiniteBody))
                "initialOverlap", placedInside, ...
                    sprintf("Bodies start %.3g m inside each other (%s), more than %g %% of LengthScale: place them apart; the engine pushes them out over the first steps.", ...
                    overlap, obj.describe(overlapBodies), 100*obj.DiagnosticPenetration)
                "deepPenetration", deep && ~obj.DiagnosticOverlapping, ...
                    sprintf("Bodies sink %.3g m into each other (%s), more than %g %% of LengthScale: reduce the step, or check LengthScale and the masses.", ...
                    sink, obj.describe(sinkBodies), 100*obj.DiagnosticPenetration)
                "jointGap", R.JointGap > obj.DiagnosticJointGap*scale, ...
                    sprintf("A joint is pulled %.3g m apart (%s), more than %g %% of LengthScale: reduce the step or raise JointIterations.", ...
                    R.JointGap, obj.describe(R.GapJoint), 100*obj.DiagnosticJointGap)
                "fastBody", R.MaxSpeed*dt > obj.DiagnosticTravel*scale, ...
                    sprintf("A body moves %.3g m in one step (%s), more than %g %% of LengthScale: it may pass through thin parts; reduce the step.", ...
                    R.MaxSpeed*dt, obj.describe(R.FastestBody), 100*obj.DiagnosticTravel)
                "fastTurn", R.MaxAngularSpeed*dt > obj.DiagnosticTurn, ...
                    sprintf("A body turns %.3g rad (%.0f deg) in one step (%s), more than %g rad: joints and curved contacts lose accuracy; reduce the step.", ...
                    R.MaxAngularSpeed*dt, rad2deg(R.MaxAngularSpeed*dt), obj.describe(R.FastestTurningBody), obj.DiagnosticTurn)
                };
            for i = 1:size(checks, 1)
                if checks{i, 2}
                    id = "phx:Simulation:" + checks{i, 1};
                    R.Warnings(end + 1) = id;
                    if ~any(obj.DiagnosticWarned == id)
                        obj.DiagnosticWarned(end + 1) = id;
                        backtrace = warning('off', 'backtrace');
                        warning(id, '%s', checks{i, 3});
                        warning(backtrace);
                    end
                end
            end
            obj.DiagnosticReport = R;

            mm = @(x) sprintf("%.3g mm", 1000*x);
            flags = "";
            if ~isempty(R.Warnings)
                flags = " | ! " + join(extractAfter(R.Warnings, "phx:Simulation:"), ", ");
            end
            if obj.DiagnosticLevel == 2
                fprintf("t = %.4g s: %d steps, %.3g ms | iterations %.3g (max %d) | residual joints %.2g, contacts %.2g | " + ...
                    "at the cap %d, %d | penetration %s | joint gap %s | speed %.3g m/s, %.3g rad/s%s\n", ...
                    R.Time, R.Steps, 1000*R.StepTime, R.Iterations, R.MaxIterations, R.JointResidual, R.ContactResidual, ...
                    R.JointIslandsAtCap, R.ContactIslandsAtCap, mm(R.Penetration), mm(R.JointGap), R.MaxSpeed, R.MaxAngularSpeed, flags);
            elseif obj.DiagnosticLevel == 3
                fprintf("PHX diagnostics at t = %.4g s: %d steps, engine %.3g ms per step (longest %.3g), %d active bodies%s\n", ...
                    R.Time, R.Steps, 1000*R.StepTime, 1000*R.MaxStepTime, R.ActiveBodies, flags);
                fprintf("  solver:      %.3g islands per step (%.3g split), %.3g iterations per island (most %d)\n", ...
                    R.Islands, R.SplitIslands, R.Iterations, R.MaxIterations);
                fprintf("  residual:    joints %.2g (%d islands at the cap), contacts %.2g (%d islands at the cap)\n", ...
                    R.JointResidual, R.JointIslandsAtCap, R.ContactResidual, R.ContactIslandsAtCap);
                fprintf("  penetration: %s, %s\n", mm(R.Penetration), obj.describe(R.PenetratingBodies));
                if R.CompliantPenetration > 0
                    fprintf("  compliant:   %s, %s\n", mm(R.CompliantPenetration), obj.describe(R.CompliantBodies));
                end
                fprintf("  joint gap:   %s, %s\n", mm(R.JointGap), obj.describe(R.GapJoint));
                fprintf("  fastest:     %.3g m/s, %s; %.3g rad/s, %s\n", R.MaxSpeed, obj.describe(R.FastestBody), ...
                    R.MaxAngularSpeed, obj.describe(R.FastestTurningBody));
            end
        end

        function objs = diagnosticObjects(obj, handles)
        %diagnosticObjects The simulated objects (bodies, joints) of engine handles, a cell row.

            objs = cell(1, numel(handles));
            if isempty(handles)
                return
            end
            if isempty(obj.DiagnosticObjects)
                found = obj.sortedBranchObjects;
                keep = cellfun(@(o) isvalid(o) && isscalar(o.ObjectHandle) && isa(o.ObjectHandle, 'uint64'), found);
                found = found(keep);
                obj.DiagnosticObjects = struct("Handles", cellfun(@(o) o.ObjectHandle, found), "Objects", {found});
            end
            for i = 1:numel(handles)
                k = find(obj.DiagnosticObjects.Handles == handles(i), 1);
                if ~isempty(k)
                    objs{i} = obj.DiagnosticObjects.Objects{k};
                end
            end
        end

        function s = describe(obj, objs)
        %describe Names objects for a diagnostic message: Name, or class and pose.

            if isempty(objs)
                s = "none";
                return
            end
            parts = strings(1, numel(objs));
            for i = 1:numel(objs)
                o = objs{i};
                if isempty(o) || ~isvalid(o)
                    parts(i) = "an object outside the simulation";
                elseif o.Name ~= ""
                    parts(i) = class(o) + " """ + o.Name + """";
                elseif isa(o, 'phx.Body')
                    parts(i) = sprintf("%s at [%.3g %.3g %.3g]", class(o), o.Position);
                elseif isa(o, 'phx.base.Joint')
                    parts(i) = class(o) + " of " + obj.describe(o.Parents);
                else
                    parts(i) = class(o);
                end
            end
            s = join(parts, " and ");
        end
    end

    methods (Access = ?phx.base.Object)
        function holdPipelines(obj)
        %holdPipelines Defers pipeline rebuilds until the matching release.
        %
        %   Deleting an object can cascade into deleting others, and each of
        %   those would otherwise rebuild the pipelines on its own. Holding
        %   collapses the whole cascade into the single rebuild that the
        %   matching releasePipelines performs. Calls nest.
        %
        % See also phx.Simulation.releasePipelines

            obj.PipelineHold = obj.PipelineHold + 1;
        end

        function releasePipelines(obj)
        %releasePipelines Ends a hold and rebuilds the pipelines.
        %
        %   The outermost release does the rebuild; nested ones only count
        %   down. A hold is only ever taken around a change to the object
        %   graph, so there is always something to rebuild for.
        %
        % See also phx.Simulation.holdPipelines

            obj.PipelineHold = max(obj.PipelineHold - 1, 0);
            if obj.PipelineHold == 0
                obj.updatePipelines;
            end
        end

        function updatePipelines(obj)
            % Held: the release rebuilds once for the whole cascade
            if obj.PipelineHold > 0
                return
            end

            % New scene: the first adaptive redraw waits for the renderer. Objects
            % added or removed while running do not: a wait at every rebuild
            % would stall scenes that change all the time
            if obj.Time == 0
                obj.RedrawSync = true;
            end

            % The diagnostics look the objects up anew, and check the first
            % step of the changed scene for bodies placed inside each other
            obj.DiagnosticObjects = [];
            obj.DiagnosticNewScene = true;

            % Prepare empty execution pipeline structs
            epStruct = @(f, o) struct("Function", f, "Objects", o);
            obj.EPCompute = epStruct([], []);
            obj.EPComplete = epStruct([], []);

            % Collect all unique objects sorted by level
            simObjects = obj.sortedBranchObjects;

            % Init all objects
            valid = true(size(simObjects));
            for i = 1:numel(simObjects)
                valid(i) = isvalid(simObjects{i}) && simObjects{i}.initObject(obj.ObjectHandle);
            end

            % Hide invalid objects
            if obj.HideInvalid
                for i = find(~valid)
                    simObjects{i}.Visible = false;
                end
            end

            % Exclude invalid objects from pipelines
            simObjects(~valid) = [];

            % Number the bodies by their place in Children: the engine reports
            % a moved body by this slot, which indexes Children directly
            n = numel(obj.Children);
            hs = zeros(1, n, 'uint64');
            for i = 1:n
                c = obj.Children{i};
                if isa(c, 'phx.Body') && isscalar(c.ObjectHandle)
                    hs(i) = c.ObjectHandle;
                end
            end
            phxEngine('set', obj.ObjectHandle, uint64(0), 'slots', hs);

            % Read everything the grouping below needs in a single pass; the
            % literal property names make these plain static reads
            n = numel(simObjects);
            simOrder = strings(1, n);
            redrawOrder = strings(1, n);
            shown = true(1, n);
            classes = strings(1, n);
            for i = 1:n
                child = simObjects{i};
                simOrder(i) = child.SimulationOrder;
                redrawOrder(i) = child.RedrawOrder;
                classes(i) = class(child);
                if obj.ExcludeInvisible
                    shown(i) = child.Visible;
                end
            end

            % Resolve state for objects preceding movement
            obj.addPipelineEntries(simObjects, classes, simOrder == "before", "resolveState", true);

            % Update view for objects preceding movement
            obj.addPipelineEntries(simObjects, classes, redrawOrder == "before" & shown, "updateView", false);

            % Resolve state for objects following movement
            obj.addPipelineEntries(simObjects, classes, simOrder == "after", "resolveState", true);

            % Update view for objects following movement
            obj.addPipelineEntries(simObjects, classes, redrawOrder == "after" & shown, "updateView", false);

            % Remove first array element (because it is empty)
            obj.EPComplete(1) = [];
            obj.EPCompute(1) = [];
        end
    end

    methods (Access = protected)
        function valid = initObject(obj, world)
            if isempty(obj.ObjectHandle)
                obj.ObjectHandle = phxEngine('setup');
                phxEngine('set', obj.ObjectHandle, uint64(0), 'gravity', obj.Gravity);
                phxEngine('set', obj.ObjectHandle, uint64(0), 'settings', struct('sleeping', false));

                % Apply the engine settings
                if ~isempty(obj.EngineSettings)
                    obj.EngineSettings.apply(obj.ObjectHandle);
                end
                if obj.DiagnosticLevel > 0
                    phxEngine('set', obj.ObjectHandle, uint64(0), 'settings', struct('diagnostics', true));
                end
            end
            valid = true;
        end

        function destroyObject(obj)
            % A simulation whose construction failed has no world yet
            if isempty(obj.ObjectHandle)
                return
            end

            % Bodies and soft bodies keep different states
            state = cell(1, numel(obj.Children));
            for i = 1:numel(obj.Children)
                state{i} = obj.Children{i}.stateTransfer;
            end

            phxEngine('clear', obj.ObjectHandle);
            obj.propagate('ObjectHandle', []);

            for i = 1:numel(obj.Children)
                if isvalid(obj.Children{i}.Graphics)
                    obj.Children{i}.stateTransfer(state{i});
                end
            end
        end
    end

    methods (Static, Access = protected)
        function resolveState(cellObjs, dt, time, world)
            obj = cellObjs{1};
            [~, T, slot] = phxEngine('step', world, dt);
            % Indexing the property in place and slicing T linearly is faster
            % than a local copy of Children or T(:, :, i)
            for i = 1:numel(slot)
                obj.Children{slot(i)}.Matrix = reshape(T((i*16)-15:(i*16)), 4, 4);
            end
        end

        function updateView(cellObjs, dt, time, world)
        end
    end

    methods (Static)
        function obj = loadobj(obj)
            obj.updatePipelines;
        end

        function objs = findTopLevel(ax)
        %findTopLevel Finds the top-level objects drawn in an axes.
        %
        %   objs = phx.Simulation.findTopLevel(ax) returns a row cell array of
        %   the valid top-level objects drawn directly in the axes ax, such as
        %   bodies, in the order of ax.Children (the most recently created
        %   first). A top-level object is one that no other object owns; the
        %   objects attached to it, such as joints, are reached through its
        %   Children. These are the objects that addObjects takes from axes.
        %
        % See also phx.Simulation.addObjects, phx.Body

            objs = {};
            children = ax.Children;
            for i = 1:numel(children)
                found = getappdata(children(i), 'phxObject');
                if ~isempty(found) && phx.Simulation.isTopLevel(found)
                    objs{end + 1} = found; %#ok<AGROW> unknown size
                end
            end
        end
    end

    methods (Static, Access = private)
        function D = mergeDiagnostics(A, B)
        %mergeDiagnostics Joins the diagnostics of two runs of steps, A before B (either may be empty).

            if isempty(A) || A.steps == 0
                D = B;
                return
            elseif isempty(B) || B.steps == 0
                D = A;
                return
            end
            D = B;
            for f = ["steps" "time" "islands" "splitislands" "iterations" "jointislandsatcap" ...
                    "contactislandsatcap" "manifolds" "nonfinite"]
                D.(f) = A.(f) + B.(f);
            end
            D.maxsteptime = max(A.maxsteptime, B.maxsteptime);
            D.maxiterations = max(A.maxiterations, B.maxiterations);
            D.residualjoints = max(A.residualjoints, B.residualjoints);       % max ignores NaN
            D.residualcontacts = max(A.residualcontacts, B.residualcontacts);
            for p = ["penetration" "penetrationbodies"; "compliantpenetration" "compliantbodies"; ...
                    "jointgap" "gapjoint"; "speed" "fastestbody"; "angularspeed" "fastestturningbody"]'
                if ~isfield(A, p(1))
                    continue
                end
                if A.(p(1)) > B.(p(1))
                    D.(p(1)) = A.(p(1));
                    D.(p(2)) = A.(p(2));
                end
            end
            if isempty(B.nonfinitebody)
                D.nonfinitebody = A.nonfinitebody;
            end
        end

        function tf = isTopLevel(simObject)
            % A valid object that no other object owns; a simulation it already
            % belongs to does not count, so a scene can be simulated again
            tf = isvalid(simObject) && ~isa(simObject, 'phx.Simulation') ...
                && all(cellfun(@(p) isa(p, 'phx.Simulation'), simObject.Parents));
        end
    end

end