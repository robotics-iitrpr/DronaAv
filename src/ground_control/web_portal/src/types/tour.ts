export type TourTrackId = 'cockpit' | 'validator' | 'config';

export type TourPhase =
  | 'Setup'
  | 'Flight'
  | 'Viz'
  | 'Telemetry'
  | 'Config & Safety';

export type TourAutoPanel = 'none' | 'preflight' | 'config';

export type TourCardPlacement = 'auto' | 'bottom-bar' | 'left-dock';

export interface TourStepConfig {
  id: string;
  phase: TourPhase;
  title: string;
  summary: string;
  highlights: string[];
  /** Exact verified data-tour="..." values rendered when panel is closed or on normal steps */
  anchors: string[];
  /** Anchor to spotlight once autoOpenPanel mounts (e.g. 'preflight-modal' | 'config-drawer') */
  panelAnchor?: string;
  /** false = passive click-shield over target cutout; true = interactive scroll/inspect allowed */
  interactive: boolean;
  /** Automatically opens panel on step enter and closes it on step exit */
  autoOpenPanel: TourAutoPanel;
  cardPlacement: TourCardPlacement;
  /** Optional primary anchor used for click-triggered scroll visibility check */
  scrollTargetAnchor?: string;
}

export interface TourTrackConfig {
  id: TourTrackId;
  label: string;
  enabled: boolean;
  steps: TourStepConfig[];
}

export interface SpotlightRect {
  id: string;
  x: number;
  y: number;
  w: number;
  h: number;
  radius: number;
  kind: 'target' | 'estop' | 'toggle';
}

export interface TourRuntimeState {
  active: boolean;
  trackId: TourTrackId;
  stepIndex: number;
  openedPanel: Exclude<TourAutoPanel, 'none'> | null;
}
