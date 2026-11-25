function phxex_stack(n, mu, tiltRate)
% PHXEX_STACK Stability of a box stack on a tilting pallet
%
% A stack of boxes stands on a pallet (a kinematic body) that tilts slowly
% until the stack slides or topples. Whether the boxes hold, slip layer by
% layer or collapse follows from the contact and friction between them.
% The drift of the top box relative to the pallet is measured with
% phx.Measure; the tilt at which it grows by 10 % is marked as the
% collapse angle.
%
% Input Arguments:
%     n        - number of stacked boxes (default 6)
%     mu       - friction coefficient of the boxes and the pallet (default 0.2)
%     tiltRate - pallet tilt rate in deg/s (default 5)
%
% Example:
%     phxex_stack            % default stack, moderate friction
%     phxex_stack(8, 0.1)    % taller stack, slippery surfaces -> slides sooner

%   Copyright 2026 HUMUSOFT s.r.o.

    arguments
        n (1, 1) double = 6
        mu (1, 1) double {mustBeGreaterThanOrEqual(mu, 0)} = 0.2
        tiltRate (1, 1) double = 5
    end

    % Figure setup
    figure(1);
    [viewer, ax] = phx.extra.Viewer("clear", "DefaultCameraTarget", [0 0 0.3], ...
        "DefaultCameraPosition", [1.8 -1.8 0.8]);

    % Box geometry (width depth height) and stacking parameters
    s = [0.3 0.3 0.1];     % size of a single box (a 1 kg carton)
    gap = 0.002;           % tiny gap to seat boxes without initial overlap

    % Static ground far below to catch anything that falls off
    phx.Body(ax, "Type", "static", "Position", [0 0 -0.5], ...
        "Shape", {"Box", "Size", [6 6 0.1], "Color", [1 1 1]});

    % Kinematic pallet - we drive its tilt directly, the boxes only respond
    % to it through contact (no joints, no constraints holding them).
    pallet = phx.Body(ax, "Type", "kinematic", "Position", [0 0 0], ...
        "Shape", {"Box", "Size", [0.8 0.8 0.05], "Color", [0.6 0.4 0.2]}, ...
        "Friction", mu);

    % Build the stack. A small random horizontal offset per box makes the
    % outcome realistic rather than a perfectly balanced ideal column.
    clr = (jet(n) + 1)/2;
    for i = 1:n
        z = 0.025 + (i - 0.5)*s(3) + i*gap;    % center height of i-th box
        off = (rand(1, 2) - 0.5)*0.01;         % small placement imperfection
        box(i) = phx.Body(ax, "Position", [off, z], ...
            "Shape", {"Box", "Size", s, "Color", clr(i, :), "Texture", "wood", "TextureBlend", 0.4}, ...
            "Friction", mu, "Mass", 1, "Inertia", [s(2)^2 + s(3)^2, s(1)^2 + s(3)^2, s(1)^2 + s(2)^2]/12);
    end

    % Measure the distance of the top box from the pallet origin; it grows
    % as the box drifts.
    drift = phx.Measure(pallet, box(n), "PointA", [0 0 0], "PointB", [0 0 0], ...
        "Overlay", true);

    % Log the pallet tilt angle over time.
    logTilt = phx.Logger(pallet, "Frequency", 50, "Parameters", "EulerAngles");

    % Simulation: let the stack settle, then tilt the pallet about the X axis.
    sim = phx.Simulation;

    % Phase 1 - settle under gravity so contacts are properly seated
    sim.step(0.5, 25);

    % Phase 2 - progressively tilt the pallet and watch the stack react
    dt = 0.004;                      % time step, one engine step each
    nSteps = 1500;                   % total tilt steps
    collapseAngle = NaN;             % tilt angle at which the stack lets go
    driftThreshold = drift.Distance*1.1;  % 110 % of initial distance counts as collapse
    for k = 1:nSteps
        tiltDeg = tiltRate * (k*dt);
        tiltRad = tiltDeg * pi/180;

        % Drive the kinematic pallet orientation; boxes follow only via
        % contact. A pose is reached within the next engine step, so it is
        % set at every step, without substeps.
        pallet.EulerAngles = [tiltRad 0 0];

        sim.step(dt);

        % Detect the onset of collapse from the measured top-box drift
        if isnan(collapseAngle) && abs(drift.Distance) > driftThreshold
            collapseAngle = tiltDeg;
        end

        if mod(k, 5) == 0
            viewer.displayText(sprintf("Tilt: %.1f deg   |   top drift: %.3f m", tiltDeg, drift.Distance));
        end
    end
    delete(sim);

    clf(figure(2));
    tiltX = logTilt.getChannel(1);          % EulerAngles channel -> [X Y Z]
    plot(logTilt.Time, tiltX(:, 1)*180/pi, "LineWidth", 1.5);
    grid on; xlabel("time [s]"); ylabel("pallet tilt [deg]");
    title(sprintf("Box stack on tilting pallet (mu = %.2f, n = %d)", mu, n));
    if ~isnan(collapseAngle)
        yline(collapseAngle, "--r", "collapse");
    end

end