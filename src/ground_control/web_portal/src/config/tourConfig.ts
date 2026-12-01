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
          'MOCK runs 100% locally in-browser with simulated ArUco odometry and fault responses.',
          'LIVE WS streams real ROS 2 JSON telemetry on :8765 and MJPEG video on :8080.',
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
        title: 'Single Active Swarm Mode',
        summary:
          'Toggle cleanly between Task 1: Line Wave and Task 2: Circular Wave so the 3D arena, 2D projection, KPIs, and validator reflect only one active formation.',
        highlights: [
          'Mode changes run an atomic Stop -> Flush -> Restart transition sequence.',
          'Trajectory rings, Z(t) history, and stale error latches flush cleanly so metrics never bleed across modes.',
        ],
        anchors: ['mode-switcher'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fsm-stepper',
        phase: 'Setup',
        title: 'Live 5-Stage FSM & Mission Clock',
        summary:
          'Monitor the active mission lifecycle (WAIT -> TAKEOFF -> ALIGN -> WAVE -> LAND), current wave cycle counter, and elapsed armed flight timer.',
        highlights: [
          'Active stage highlights in electric blue (or amber when phase-frozen in hover).',
          'Tracks completed wave cycles against totalCycles and armed flight clock in mm:ss.',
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
          'Inspect Green / Yellow / Red readiness rules, the 4-layer ROS Pipeline Strip, Primus V5 Motor Bench, and Isotropic 2D Algo Dry-Run inside the auto-opened validator.',
        highlights: [
          'Green = all checks pass; Yellow = REQUIRED gates pass with OPTIONAL advisory active; Red = required gate, motor check, or physical sign-off pending.',
          'Scroll freely inside the validator tabs to inspect sensor bounds, camera preview, and algo frustum geometry.',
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
        title: 'Guarded Mission Lifecycle Controls',
        summary:
          'Execute 2-step Arm/Disarm, sequential Takeoff / Align / Start Wave / Safe Land, phase-preserving Hover / Freeze, and clean session restarts.',
        highlights: [
          'Arm and Takeoff are intercepted by the Pre-Flight Override modal whenever caution or warning flags remain active.',
          'Hover / Freeze pauses the wave phase smoothly without dropping altitude or resetting formation state.',
        ],
        anchors: ['mission-controls'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fault-sim',
        phase: 'Flight',
        title: 'Self-Healing Fault Simulator',
        summary:
          'Inject offline faults to verify autonomous fault isolation, proximity hold guards, and non-crossing swarm contraction before hardware flights.',
        highlights: [
          'Freeze Drone & Drop ArUco Odom test the 3s Fly-Grace + 3s Hover-Wait countdown and < 0.45 m proximity early-hold.',
          'Drift Spike and Instant Kill exercise telemetry alerts, eviction, and smooth ring/line contraction.',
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
          'Inspect swarm geometry in the Three.js 3D Arena (Isometric / Side / Top-Down) or switch to the adaptive 2D projection view.',
        highlights: [
          'Renders expected paths, actual trails, drift tethers, proximity beams, arena geofence box, and the 10 ft camera FOV cone.',
          'Adapts automatically between Line Wave X-Z/Y-Z elevation and Circular Wave X-Y radar + Z(t) strip chart.',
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
        title: 'Swarm Health KPIs & Event Audit',
        summary:
          'Track real-time RMS drift, pairwise separation d_min vs. d_safe, geofence/FOV compliance, ArUco lock %, and the timestamped event console.',
        highlights: [
          'Swarm Health surfaces immediate safety margins for inter-drone spacing and camera FOV containment.',
          'Event Console filters ALERTS, COMMANDS, and FSM transitions with exact timestamps.',
        ],
        anchors: ['swarm-health', 'event-console'],
        interactive: false,
        autoOpenPanel: 'none',
        cardPlacement: 'auto',
      },
      {
        id: 'fleet-section',
        phase: 'Telemetry',
        title: 'Scalable Drone Fleet & Overrides',
        summary:
          'Monitor individual drones with auto-scaling layouts (detailed cards for N <= 4, compact table for N = 5..10), drift bars, and per-drone fault overrides.',
        highlights: [
          'Displays per-axis dX / dY / dZ drift bars, 1S battery voltage window, and progressive fault countdown pills.',
          'Provides guarded 2-step Kill/Evict and Cancel Fault controls per namespace.',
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
          'Open the 5-tab real-time 30 s telemetry plotter or record synchronized 44-column flight CSV logs with an automatic Post-Flight Accuracy Report.',
        highlights: [
          'Live Graphs plots IMU attitude, position, drift & d_min, battery/Hz, and speed/PWM on crisp studio canvases.',
          'Stopping CSV recording compiles flight metrics into the Post-Flight Summary modal and exports the .csv file.',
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
          'REMOTE E-STOP stays permanently unblurred and clickable throughout every step of this walkthrough.',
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
