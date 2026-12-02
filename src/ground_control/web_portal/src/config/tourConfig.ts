import type { TourTrackConfig, TourTrackId } from '../types/tour';

export const ALWAYS_UNBLURRED_ANCHORS = ['remote-estop', 'tour-toggle'] as const;

export const TOUR_SCROLL_DURATION_MS = 500;

export const TOUR_CUTOUT_PADDING_PX = 6;

export const TOUR_PANEL_CUTOUT_PADDING_PX = 4;

export const TOUR_INTERNAL_SCROLL_SELECTORS = [
  '[data-tour="preflight-modal"]',
  '[data-tour="config-drawer"]',
  '[data-tour="tour-quickjump-menu"]',
] as const;

export const TOUR_TRACKS: Record<TourTrackId, TourTrackConfig> = {
  cockpit: {
    id: 'cockpit',
    label: 'Cockpit Walkthrough',
    enabled: true,
    steps: [
      {
        id: 'source-mode',
        phase: 'Setup',
        title: 'Telemetry Source (Live WS vs. Mock)',
        summary:
          'Switch cleanly between offline 30 Hz synthetic telemetry (MOCK) and the two-lane live ROS 2 stack (LIVE WS: websocket_server + video_server).',
        highlights: [
          'LIVE WS enforces strict NA pure-hardware telemetry — showing AWAITING TELEMETRY with zero phantom (0, 0, 0) markers or false alarms until real ROS packets arrive.',
          'MOCK runs 100% locally in-browser with full physics emulation, 3-branch kill testing, and single-drone soft landing.',
          'For live flight safety, this interactive walkthrough is only available in MOCK mode and auto-exits when switching to LIVE WS.',
        ],
        anchors: ['source-switcher'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'formation-mode',
        phase: 'Setup',
        title: 'Single Active Swarm Mode & Separation Geometry',
        summary:
          'Toggle cleanly between Task 1: Line Wave and Task 2: Circular Wave so the 3D arena, 2D projection, KPIs, and validator reflect only one active formation.',
        highlights: [
          'Circular Wave enforces a 2D XY cylindrical proximity guard (blocking vertical stacking & falling-drone impact), while Line Wave keeps 3D Euclidean separation.',
          'Mode changes run an atomic Stop -> Flush -> Restart transition sequence so trajectory rings and error latches never bleed across modes.',
        ],
        anchors: ['mode-switcher'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fsm-stepper',
        phase: 'Setup',
        title: 'Live Unified FSM & State Badges',
        summary:
          'Monitor the active mission lifecycle — including READY_TO_START, SINGLE_LAND_HOLD, OBSTACLE_HOLD, nominal wave stages, cycle counter, and armed flight timer.',
        highlights: [
          'READY_TO_START holds all drones idle on floor pads until operator clicks Start Swarm; SINGLE_LAND_HOLD lands one drone while survivors hold; OBSTACLE_HOLD latches unverified airborne hazards.',
          'Displays NA in Live mode for unreceived telemetry fields instead of synthetic 0 values.',
        ],
        anchors: ['fsm-stepper'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'preflight-gate',
        phase: 'Setup',
        title: '3-Color Pre-Flight Readiness Gate',
        summary:
          'Inspect Green / Yellow / Red readiness rules, the 4-layer ROS Pipeline Strip, Primus V5 Motor Bench, and Algo Dry-Run inside the auto-opened validator.',
        highlights: [
          'Tab 3 Algo Dry-Run validates 2D XY planar separation for Circular Wave rings (N -> N-1 -> 2) alongside 16:9 VFOV crest clearance (Line Wave validates 3D separation).',
          'Green = all checks pass; Yellow = REQUIRED gates pass with OPTIONAL advisory active; Red = required gate, motor check, or physical sign-off pending.',
          'The modal auto-opened for this step and closes automatically when you click Next, Back, or Stop Tour.',
        ],
        anchors: ['preflight-pill'],
        panelAnchor: 'preflight-modal',
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
      {
        id: 'mission-controls',
        phase: 'Flight',
        title: 'Start Swarm Gate, Speed Scaling & Recovery Bar',
        summary:
          'Launch cleanly with Start Swarm, tune wave speed live (0.5x–1.25x), toggle Hover / Freeze, or respond to conditional OBSTACLE_HOLD / SINGLE_LAND_HOLD recovery bars.',
        highlights: [
          'Webpage-first Start Swarm button releases READY_TO_START -> TAKEOFF with a 3.5 s closed-loop watchdog surfacing exact Coral Red root-cause errors if offline or missing odom.',
          'Live Mid-Wave Speed Scaling (0.5x–1.25x) uses a smooth 0.6 s quintic ramp with zero setpoint jump; OBSTACLE_HOLD surfaces Land Surviving Drones / Confirm Floor Clear actions.',
        ],
        anchors: ['mission-controls'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fault-sim',
        phase: 'Flight',
        title: '3-Branch Self-Healing & Fault Simulator',
        summary:
          'Inject offline faults to verify 3-branch KILL_AND_CLEAR logic, 2D XY proximity early-hold, and non-crossing N -> N-1 swarm contraction before hardware flights.',
        highlights: [
          'Tumble Kill (Branch B) simulates mid-air flip + odom vanish -> 1.5 s ballistic wait -> N-1 shrink; Ignore Kill (Branch C) triggers OBSTACLE_HOLD until Confirm Floor Clear.',
          'Freeze Drone (3s+3s), Drop Odom, Instant Kill (Branch A floor touchdown), and Drift Spike remain one-click testable offline.',
        ],
        anchors: ['mock-fault-injectors'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'viz-stage',
        phase: 'Viz',
        title: '3D Arena & 2D Projection Stage',
        summary:
          'Inspect swarm geometry in the Three.js 3D Arena or switch to the adaptive 2D projection view with pure-hardware zero-phantom guards.',
        highlights: [
          'Unreceived Live drones remain hidden until first odom packet; LANDED drones dim cleanly on the floor pad.',
          'Circular mode draws 2D XY proximity beams and pulsing Coral Red vertical hazard cylinders/rings whenever OBSTACLE_HOLD keeps an unverified drone in air.',
        ],
        anchors: ['viz-stage'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'camera-panel',
        phase: 'Viz',
        title: 'Native-Aspect Overhead Camera',
        summary:
          'View the dedicated MJPEG video lane with zero aspect-ratio stretching, ROS image topic & FPS selectors, and the safe floor placement guide.',
        highlights: [
          'Toggle Fit / 1:1 Native scaling to inspect overhead frames without distortion.',
          'Enable the 80% FOV overlay guide to verify drone takeoff positions sit safely inside the camera frustum.',
        ],
        anchors: ['camera-panel'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'health-events',
        phase: 'Telemetry',
        title: 'Swarm Health KPIs (2D XY / 3D) & Event Audit',
        summary:
          'Track RMS drift, mode-aware 2D XY / 3D pairwise separation d_min, geofence/FOV compliance, ArUco lock %, and timestamped event logs.',
        highlights: [
          'Live 2D XY (Circular) vs 3D (Line) badge beside Min Separation shows the exact separation law active; KPIs display NA before live telemetry arrives.',
          'Event Console audits START_SWARM, START_FAILED, SET_SPEED, LAND_DRONE, OBSTACLE_HOLD, and CONFIRM_FLOOR_CLEAR with severity color tags.',
        ],
        anchors: ['swarm-health', 'event-console'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fleet-section',
        phase: 'Telemetry',
        title: 'Drone Fleet Telemetry, Per-Drone Land & Kill',
        summary:
          'Monitor individual drones with auto-scaling layouts (cards for N <= 4, compact table for N = 5..10), strict NA readouts, and per-drone 2-step Land / Kill controls.',
        highlights: [
          'Per-drone 2-step Land soft-lands one drone in SINGLE_LAND_HOLD while surviving N-1 hold hover frozen, then smoothly reconfigures to N-1 wave.',
          'Shows AWAITING TELEMETRY / NA before packets arrive, plus READY, ACTIVE, MONITORING, KILLING, LANDING, LANDED, and OBSTACLE HOLD lifecycle badges.',
        ],
        anchors: ['fleet-section'],
        scrollTargetAnchor: 'fleet-section',
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'graphs-csv',
        phase: 'Telemetry',
        title: 'Live Continuous Graphs & 44-Col CSV',
        summary:
          'Open the 5-tab real-time 30 s telemetry plotter with pen-up null gaps or record synchronized 44-column flight CSV logs with NA null safety.',
        highlights: [
          'Live Graphs renders clean pen-up line breaks for missing null samples and shows NA in hover tooltips rather than faking zero lines.',
          'Stopping CSV recording compiles flight metrics and exports all 44 columns cleanly with consistent NA formatting for unreceived values.',
        ],
        anchors: ['live-graphs-btn', 'csv-btn'],
        scrollTargetAnchor: 'live-graphs-btn',
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'config-mapper',
        phase: 'Config & Safety',
        title: 'Runtime Config & ROS 2 Topic Mapper',
        summary:
          'Configure all 7 persisted localStorage mapping sections in one drawer so UI components never hardcode ROS 2 topics, namespaces, or endpoints.',
        highlights: [
          '1–2: Hardware/Sim Presets and Two-Lane WebSocket (:8765) + MJPEG (:8080) URLs.',
          '3–4: Dynamic Drone Namespaces & ArUco IDs (1–10) plus {ns} Telemetry Topic Templates.',
          '5–7: Command/Service Bindings, Dot-Notation JSON Field Extractors, and Pre-Flight Validator Endpoints.',
        ],
        anchors: ['config-btn'],
        panelAnchor: 'config-drawer',
        interactive: true,
        autoOpenPanel: 'config',
        cardPlacement: 'left-dock',
      },
      {
        id: 'topics-estop',
        phase: 'Config & Safety',
        title: 'All Topics Inspector & Remote E-Stop',
        summary:
          'Inspect live ROS 2 topic rates/JSON payloads in Topics, and trigger immediate global emergency disarm anytime via single-click REMOTE E-STOP (Alt+Shift+X).',
        highlights: [
          'Topics Inspector verifies discovered ROS 2 topic names, message types, live Hz, and latest parsed payloads.',
          'Single-click REMOTE E-STOP immediately overrides every state including READY_TO_START, SINGLE_LAND_HOLD, and OBSTACLE_HOLD.',
        ],
        anchors: ['topics-btn', 'remote-estop'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
    ],
  },
  validator: {
    id: 'validator',
    label: 'Pre-Flight Validator Deep Dive',
    enabled: false,
    steps: [
      {
        id: 'validator-pipeline',
        phase: 'Setup',
        title: '4-Layer ROS 2 Pipeline Strip',
        summary:
          'Audits Vision -> Traj -> Ctrl -> FC/Sim and GCS/E-Stop graph topology, single-owner publishers, DDS QoS compatibility, and live data-plane Hz.',
        highlights: [
          'Exempts dormant command edges from false 0 Hz warnings while catching broken runtime links.',
        ],
        anchors: ['pipeline-strip'],
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
      {
        id: 'validator-tabs',
        phase: 'Setup',
        title: 'Validator Workspace Tabs',
        summary:
          'Switch between Sensor & IMU Gates, Primus V5 Motor Bench, 2D Algo Dry-Run, and Physical ArUco Tag Sign-Offs.',
        highlights: [
          'Tab badges surface warning/failure counts directly and jump straight to the failing subsystem.',
        ],
        anchors: ['preflight-tabs'],
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
      {
        id: 'validator-camera',
        phase: 'Viz',
        title: 'Embedded Validator Camera Preview',
        summary:
          'Verify overhead camera lock, exposure/sharpness diagnostics, and 80% FOV floor placement without leaving the validator.',
        highlights: [
          'Displays native-aspect MJPEG or simulated ArUco checkerboard view side-by-side with optical diagnostics.',
        ],
        anchors: ['preflight-camera-preview'],
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
      {
        id: 'validator-tags',
        phase: 'Setup',
        title: 'ArUco Tag Size & Orientation Sign-Off',
        summary:
          'Confirm physical marker size in millimeters, nose-axis alignment, and the four mandatory operator readiness sign-offs.',
        highlights: [
          'Syncs configured marker_size_m against live /aruco/diagnostics measurements.',
        ],
        anchors: ['tag-verification'],
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
      {
        id: 'validator-footer',
        phase: 'Config & Safety',
        title: 'Readiness Gate & Certificate Export',
        summary:
          'Review final Green / Yellow / Red verdict rules, apply formation edits to Mock Sim, or export the signed JSON Pre-Flight Certificate.',
        highlights: [
          'Advisory gate logs any operator override cleanly to the Event Console and flight CSV.',
        ],
        anchors: ['preflight-gate-footer'],
        interactive: true,
        autoOpenPanel: 'preflight',
        cardPlacement: 'bottom-bar',
      },
    ],
  },
  config: {
    id: 'config',
    label: 'Topic Mapper Deep Dive',
    enabled: false,
    steps: [],
  },
};
