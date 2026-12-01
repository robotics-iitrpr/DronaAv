import { DRONE_IDENTITY_PALETTE } from './constants';
import { buildDroneSlots, PRESET_PROFILES } from './profiles';
import { VALIDATOR_TOPICS } from './validatorConfig';
import type {
  DroneSlotConfig,
  ProfileId,
  TopicConfig,
} from '../types/swarm';

const STORAGE_KEY = 'swarm_gcs_topic_config_v1';

export function cloneTopicConfig(cfg: TopicConfig): TopicConfig {
  return JSON.parse(JSON.stringify(cfg)) as TopicConfig;
}

export function getPresetConfig(
  profileId: Exclude<ProfileId, 'custom'>,
  droneCount?: number
): TopicConfig {
  const base = cloneTopicConfig(PRESET_PROFILES[profileId]);
  if (typeof droneCount === 'number' && droneCount >= 1 && droneCount <= 10) {
    base.drones = buildDroneSlots(droneCount, profileId);
  }
  return base;
}

export function scaleDroneSlotsInConfig(
  config: TopicConfig,
  targetCount: number
): TopicConfig {
  const clamped = Math.max(1, Math.min(10, Math.round(targetCount)));
  const next = cloneTopicConfig(config);
  if (next.drones.length === clamped) {
    return next;
  }
  if (clamped < next.drones.length) {
    next.drones = next.drones.slice(0, clamped);
    return next;
  }

  const templateProfile: ProfileId =
    next.profileId === 'custom' ? 'sim_circular_x3' : next.profileId;
  const generated = buildDroneSlots(clamped, templateProfile);
  for (let i = next.drones.length; i < clamped; i += 1) {
    next.drones.push({
      ...generated[i],
      color: DRONE_IDENTITY_PALETTE[i % DRONE_IDENTITY_PALETTE.length],
    });
  }
  return next;
}

export function resolveTopicTemplate(
  template: string,
  drone?: DroneSlotConfig,
  indexZeroBased?: number
): string {
  if (!template) return '';
  if (!drone) return template.trim();
  const idx = typeof indexZeroBased === 'number' ? indexZeroBased : drone.arucoId;
  return template
    .trim()
    .replace(/\{ns\}/g, drone.namespace)
    .replace(/\{index\}/g, String(idx))
    .replace(/\{id1\}/g, String(idx + 1));
}

export function extractByFieldPath(
  source: unknown,
  dotPath: string
): unknown {
  if (!source || typeof source !== 'object' || !dotPath.trim()) {
    return undefined;
  }
  const segments = dotPath.trim().split('.');
  let cursor: unknown = source;
  for (const seg of segments) {
    if (cursor === null || cursor === undefined) {
      return undefined;
    }
    if (Array.isArray(cursor)) {
      const idx = Number(seg);
      if (!Number.isInteger(idx) || idx < 0 || idx >= cursor.length) {
        return undefined;
      }
      cursor = cursor[idx];
    } else if (typeof cursor === 'object') {
      cursor = (cursor as Record<string, unknown>)[seg];
    } else {
      return undefined;
    }
  }
  return cursor;
}

export function extractNumberByPath(
  source: unknown,
  dotPath: string
): number | undefined {
  const val = extractByFieldPath(source, dotPath);
  if (typeof val === 'number' && Number.isFinite(val)) {
    return val;
  }
  if (typeof val === 'string' && val.trim() !== '') {
    const parsed = Number(val);
    if (Number.isFinite(parsed)) return parsed;
  }
  return undefined;
}

export function loadPersistedTopicConfig(): TopicConfig {
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) {
      return getPresetConfig('sim_circular_x3', 4);
    }
    const parsed = JSON.parse(raw) as Partial<TopicConfig>;
    if (
      parsed &&
      typeof parsed.wsUrl === 'string' &&
      typeof parsed.videoUrl === 'string' &&
      Array.isArray(parsed.drones) &&
      parsed.drones.length > 0 &&
      parsed.telemetryTemplates &&
      parsed.fieldPaths &&
      parsed.commands
    ) {
      const basePreset =
        parsed.profileId &&
        parsed.profileId !== 'custom' &&
        parsed.profileId in PRESET_PROFILES
          ? PRESET_PROFILES[parsed.profileId]
          : PRESET_PROFILES.sim_circular_x3;
      const vt = parsed.validatorTopics;
      return {
        ...parsed,
        swarmCommandTopic:
          typeof parsed.swarmCommandTopic === 'string' &&
          parsed.swarmCommandTopic.trim()
            ? parsed.swarmCommandTopic.trim()
            : '/swarm/command',
        mockFaultTopic:
          typeof parsed.mockFaultTopic === 'string' &&
          parsed.mockFaultTopic.trim()
            ? parsed.mockFaultTopic.trim()
            : '/swarm/mock_fault',
        validatorTopics: {
          preflightStatus:
            typeof vt?.preflightStatus === 'string' && vt.preflightStatus.trim()
              ? vt.preflightStatus.trim()
              : VALIDATOR_TOPICS.preflightStatus,
          preflightAck:
            typeof vt?.preflightAck === 'string' && vt.preflightAck.trim()
              ? vt.preflightAck.trim()
              : VALIDATOR_TOPICS.preflightAck,
          preflightDryrun:
            typeof vt?.preflightDryrun === 'string' && vt.preflightDryrun.trim()
              ? vt.preflightDryrun.trim()
              : VALIDATOR_TOPICS.preflightDryrun,
          motorTest:
            typeof vt?.motorTest === 'string' && vt.motorTest.trim()
              ? vt.motorTest.trim()
              : VALIDATOR_TOPICS.motorTest,
          arucoDiagnostics:
            typeof vt?.arucoDiagnostics === 'string' && vt.arucoDiagnostics.trim()
              ? vt.arucoDiagnostics.trim()
              : VALIDATOR_TOPICS.arucoDiagnostics,
          fcStatusTemplate:
            typeof vt?.fcStatusTemplate === 'string'
              ? vt.fcStatusTemplate
              : basePreset.validatorTopics.fcStatusTemplate,
        },
      } as TopicConfig;
    }
  } catch {
    // Fall back to default preset if storage is unavailable or corrupted
  }
  return getPresetConfig('sim_circular_x3', 4);
}

export function savePersistedTopicConfig(config: TopicConfig): void {
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(config));
  } catch {
    // Ignore quota errors in restricted webviews
  }
}

export function clearPersistedTopicConfig(): TopicConfig {
  try {
    window.localStorage.removeItem(STORAGE_KEY);
  } catch {
    // Ignore storage access errors
  }
  return getPresetConfig('sim_circular_x3', 4);
}

export function buildVideoStreamUrl(
  videoBaseUrl: string,
  topic: string,
  fps: number,
  width = 960,
  quality = 75,
  nonce = 0
): string {
  const base = videoBaseUrl.replace(/\/+$/, '');
  const params = new URLSearchParams({
    topic,
    fps: String(fps),
    width: String(width),
    quality: String(quality),
  });
  if (nonce > 0) {
    params.set('_t', String(nonce));
  }
  return `${base}/stream?${params.toString()}`;
}

export function buildVideoTopicsUrl(videoBaseUrl: string): string {
  return `${videoBaseUrl.replace(/\/+$/, '')}/topics`;
}

export function buildVideoHealthUrl(videoBaseUrl: string): string {
  return `${videoBaseUrl.replace(/\/+$/, '')}/health`;
}
