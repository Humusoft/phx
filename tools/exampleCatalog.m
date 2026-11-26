function catalog = exampleCatalog
%EXAMPLECATALOG Grouping and thumbnail timing of the phxex_* examples.
%
%   CATALOG = EXAMPLECATALOG returns a table with one row per example that
%   needs something the example file itself cannot say: the gallery section
%   it belongs to and, optionally, how deep into the run its thumbnail is
%   grabbed.
%
%   An example does not have to be listed here - unlisted phxex_*.m files fall
%   into the "Other" section with the default delay, and a "% Category: <name>"
%   line in the example header always wins over this table. A phxex_*.slx file
%   is in the gallery only when it is listed here with a Summary.
%
%   Columns:
%     Category - gallery section, must be one of the sections listed in
%                the CategoryOrder constant of buildExampleDocs
%     Delay    - seconds into the run when the thumbnail is captured;
%                NaN uses the default of buildExampleDocs
%     Summary  - gallery caption; needed only by Simulink examples,
%                which have no H1 line to read it from
%     Press    - buttons an interactive example needs pressed before
%                its thumbnail can show anything, comma separated
%
%   See also buildExampleDocs, captureExampleThumb

%   Copyright 2026 HUMUSOFT s.r.o.

    rows = [ ...
        entry("phxex_minimal",     "Basics and geometry",            3)
        entry("phxex_shapes",      "Basics and geometry",            8)
        entry("phxex_cartpendulum", "Basics and geometry",           7)
        entry("phxex_gravity",     "Basics and geometry",            6)
        entry("phxex_slide",       "Basics and geometry",            5)
        entry("phxex_terrain",     "Basics and geometry",            8)
        entry("phxex_raycast",     "Basics and geometry",            7)  % sim time ~10 s, where the orbit aims the fan at the camera

        entry("phxex_jenga",       "Contacts, stacking and granular", 6)
        entry("phxex_stack",       "Contacts, stacking and granular", 6)
        entry("phxex_droptest",    "Contacts, stacking and granular", 6)
        entry("phxex_soil",        "Contacts, stacking and granular", 20)
        entry("phxex_grip",        "Contacts, stacking and granular", 10)
        entry("phxex_isolation",   "Contacts, stacking and granular", 22)
        entry("phxex_eulerdisk",   "Contacts, stacking and granular",  4)
        entry("phxex_drum",        "Contacts, stacking and granular", 30)
        entry("phxex_soilparticles", "Contacts, stacking and granular", 15)
        entry("phxex_softball",    "Contacts, stacking and granular",  3)
        entry("phxex_cantilever",  "Contacts, stacking and granular", 10)  % the balls on the plates, the beams bent
        entry("phxex_plow",        "Contacts, stacking and granular", 40)  % wall-clock, ~3x slower than real time; the tine bent in the soil

        entry("phxex_gears",       "Mechanisms and machines",         6)
        entry("phxex_wankel",      "Mechanisms and machines",        10)
        entry("phxex_vengine",     "Mechanisms and machines",        10)
        entry("phxex_camvalve",    "Mechanisms and machines",        10)
        entry("phxex_screwconv",   "Mechanisms and machines",        12)
        entry("phxex_conveyors",   "Mechanisms and machines",        15)
        entry("phxex_beltmaze",    "Mechanisms and machines",         8)
        entry("phxex_bowlfeeder",  "Mechanisms and machines",        40)  % wall-clock, ~5x slower than real time; lands with parts on the track
        entry("phxex_trainwheel",  "Mechanisms and machines",         8)
        entry("phxex_coaster",     "Mechanisms and machines",        21)  % wall-clock: a long build, then faster than real time; the train is in the loop for only ~0.3 s, so check a re-shot tile
        entry("phxex_tackle",      "Mechanisms and machines",        10)
        entry("phxex_ringpress",   "Mechanisms and machines",        18)  % wall-clock; the first ring crushed, its force curve drawn

        entry("phxex_buggy",       "Vehicles, robots and control",   10)
        entry("phxex_segway",      "Vehicles, robots and control",   18)
        entry("phxex_drone",       "Vehicles, robots and control",   15)
        entry("phxex_rocket",      "Vehicles, robots and control",   12)
        entry("phxex_balance",     "Vehicles, robots and control",    4)
        entry("phxex_balancewater", "Vehicles, robots and control",  10)  % wall-clock, ~1.6x slower than real time; the ball on its first move, the water sloshing
        entry("phxex_antisway",    "Vehicles, robots and control",   12)
        entry("phxex_swingover",   "Vehicles, robots and control",   16, "", "Build walls,Simulate")
        entry("phxex_sim_swingover", "Vehicles, robots and control", 24, "Simulink version: a scheduled trolley path swings the load over the wall")
        entry("phxex_sim_stand",     "Vehicles, robots and control",  8, "Simulink: a buggy on four shaker stands, each driven by its own sine wave")
        entry("phxex_sim_ballplate2", "Vehicles, robots and control", 20, "Simulink: tilting a bowl steers the centroid of two balls along a reference path")
        entry("phxex_sim_sorter",    "Vehicles, robots and control", 30, "Simulink: a camera tells the parts apart by colour and a trapdoor sorts them into two bins")
        entry("phxex_gyrostab",    "Vehicles, robots and control",   20)
        entry("phxex_stairfall",   "Vehicles, robots and control",    8)
        entry("phxex_walker",      "Vehicles, robots and control",    1)  % the chase camera is still close in at the start
        entry("phxex_kinova",      "Vehicles, robots and control",   13)  % wall-clock; the plan and the import take about 4.5 s before the arm moves
        entry("phxex_delta",       "Vehicles, robots and control",   19)  % wall-clock, the build takes ~7 s; four blocks out over the edge, the fifth is let go at sim 12.6 s
        entry("phxex_seaplate",    "Vehicles, robots and control",   12)  % wall-clock, runs faster than real time; afloat, the ball still on the plate
        entry("phxex_airbag",      "Vehicles, robots and control",    8)

        entry("phxex_magnets",     "Fields, magnetism and fluids",   15)
        entry("phxex_magpendulum", "Fields, magnetism and fluids",   12)
        entry("phxex_charges",     "Fields, magnetism and fluids",   10)
        entry("phxex_rotmagdip",   "Fields, magnetism and fluids",   10)
        entry("phxex_maglev",      "Fields, magnetism and fluids",   10)
        entry("phxex_magcrane",    "Fields, magnetism and fluids",   10)  % mid-travel, the rotor hanging under the live magnet
        entry("phxex_sorter",      "Fields, magnetism and fluids",   12)
        entry("phxex_capacitor",   "Fields, magnetism and fluids",   25)
        entry("phxex_buoyancy",    "Fields, magnetism and fluids",   15)
        entry("phxex_dambreak",    "Fields, magnetism and fluids",   15)  % wall-clock, ~14x slower than real time; the wave running along the tank
        entry("phxex_satellite",   "Fields, magnetism and fluids",   18)  % wall-clock, ~2x slower than real time; the filled satellite tipping over

        entry("phxex_bowling",     "Analysis and workflows",         15)
        entry("phxex_validate",    "Analysis and workflows",         20)
        entry("phxex_determinism", "Analysis and workflows",         15)
        entry("phxex_noview",      "Analysis and workflows",         15)
        entry("phxex_multisim",    "Analysis and workflows",         10)
        ];

    catalog = struct2table(rows);
    catalog.Properties.RowNames = catalog.Name;

end

function s = entry(name, category, delay, summary, press)
    arguments
        name, category, delay
        summary (1, 1) string = ""      % only Simulink examples need one
        press (1, 1) string = ""        % only interactive examples need one
    end
    s = struct("Name", string(name), "Category", string(category), ...
        "Delay", delay, "Summary", summary, "Press", press);
end
