import React, { useEffect, useState } from 'react';
import { Plus, RotateCcw, Save, Settings2, Trash2, X } from 'lucide-react';
import { DRONE_IDENTITY_PALETTE } from '../../config/constants';
import { PROFILE_META } from '../../config/profiles';
import { cloneTopicConfig, getPresetConfig } from '../../config/topicConfig';
import { useSwarmStore } from '../../store/swarmStore';
import type {
  CommandActionKey,
  FieldPathMapping,
  ProfileId,
  TelemetryTopicTemplates,
  TopicConfig,
  ValidatorTopicConfig,
} from '../../types/swarm';

export const ConfigMapperDrawer: React.FC = () => {
  const open = useSwarmStore((s) => s.configDrawerOpen);
  const topicConfig = useSwarmStore((s) => s.topicConfig);
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);

  const setConfigDrawerOpen = useSwarmStore((s) => s.setConfigDrawerOpen);
  const saveTopicConfig = useSwarmStore((s) => s.saveTopicConfig);
  const resetTopicConfigToDefault = useSwarmStore(
    (s) => s.resetTopicConfigToDefault
  );

  const [draft, setDraft] = useState<TopicConfig>(() =>
    cloneTopicConfig(topicConfig)
  );

  useEffect(() => {
    if (open) {
      setDraft(cloneTopicConfig(topicConfig));
    }
  }, [open, topicConfig]);

  if (!open) return null;

  const handlePresetChange = (profileId: ProfileId) => {
    if (profileId === 'custom') {
      setDraft((d) => ({ ...d, profileId: 'custom' }));
      return;
    }
    const preset = getPresetConfig(profileId, draft.drones.length);
    setDraft(preset);
  };

  const handleAddDrone = () => {
    if (draft.drones.length >= 10) return;
    const nextIdx = draft.drones.length;
    const id1 = nextIdx + 1;
    const ns =
      draft.profileId === 'sim_aruco_line'
        ? `drone_${nextIdx}`
        : draft.profileId === 'hardware_pluto'
          ? `d${id1}`
          : `X3_${id1}`;
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      drones: [
        ...d.drones,
        {
          id: `slot_${id1}`,
          namespace: ns,
          arucoId: nextIdx,
          label: `Drone ${id1}`,
          color: DRONE_IDENTITY_PALETTE[nextIdx % DRONE_IDENTITY_PALETTE.length],
        },
      ],
    }));
  };

  const handleRemoveDrone = (idx: number) => {
    if (draft.drones.length <= 1) return;
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      drones: d.drones.filter((_, i) => i !== idx),
    }));
  };

  const updateTemplate = (key: keyof TelemetryTopicTemplates, value: string) => {
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      telemetryTemplates: { ...d.telemetryTemplates, [key]: value },
    }));
  };

  const updateFieldPath = (key: keyof FieldPathMapping, value: string) => {
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      fieldPaths: { ...d.fieldPaths, [key]: value },
    }));
  };

  const updateValidatorTopic = (
    key: keyof ValidatorTopicConfig,
    value: string
  ) => {
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      validatorTopics: { ...d.validatorTopics, [key]: value },
    }));
  };

  const updateCommandTarget = (
    key: CommandActionKey,
    field: 'targetTemplate' | 'interfaceType' | 'transport',
    value: string
  ) => {
    setDraft((d) => ({
      ...d,
      profileId: 'custom',
      commands: {
        ...d.commands,
        [key]: {
          ...d.commands[key],
          [field]: value,
        },
      },
    }));
  };

  const handleSave = () => {
    saveTopicConfig(draft);
    setConfigDrawerOpen(false);
  };

  return (
    <div className="fixed inset-0 z-40 flex justify-end bg-slate-900/25 backdrop-blur-xs">
      <div
        data-tour="config-drawer"
        className="flex h-full w-full max-w-2xl flex-col border-l border-[#D6E6F7] bg-white shadow-2xl"
      >
        {/* Drawer Header */}
        <div className="flex items-center justify-between border-b border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3.5">
          <div className="flex items-center gap-2">
            <Settings2 className="h-5 w-5 text-[#0284C7]" />
            <div>
              <h2 className="text-sm font-bold text-[#0F172A]">
                Runtime Config & ROS 2 Topic Mapper
              </h2>
              <p className="text-[11px] text-[#475569]">
                Persisted in localStorage — zero hardcoded topics in UI components
              </p>
            </div>
          </div>
          <button
            type="button"
            onClick={() => setConfigDrawerOpen(false)}
            className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB]"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <datalist id="discovered-ros-topics">
          {discoveredTopics.map((t) => (
            <option key={t.name} value={t.name}>
              {t.type}
            </option>
          ))}
        </datalist>

        {/* Scrollable Content */}
        <div className="flex-1 space-y-5 overflow-y-auto p-5 text-xs">
          {/* 1. Profile Preset Selector */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              1. Hardware / Simulation Preset
            </h3>
            <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
              {(Object.keys(PROFILE_META) as ProfileId[]).map((pid) => (
                <button
                  key={pid}
                  type="button"
                  onClick={() => handlePresetChange(pid)}
                  className={`rounded-xl border p-2.5 text-left transition ${
                    draft.profileId === pid
                      ? 'border-[#0284C7] bg-sky-50/80 shadow-xs'
                      : 'border-[#D6E6F7] bg-white hover:bg-[#F8FBFF]'
                  }`}
                >
                  <div className="font-bold text-[#0F172A]">
                    {PROFILE_META[pid].name}
                  </div>
                  <div className="mt-0.5 text-[10px] text-[#475569]">
                    {PROFILE_META[pid].subtitle}
                  </div>
                </button>
              ))}
            </div>
          </section>

          {/* 2. Localhost Bridge Endpoints */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              2. Two-Lane Localhost Endpoints
            </h3>
            <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-3">
              <label className="flex flex-col gap-1">
                <span className="text-[11px] font-semibold text-[#475569]">
                  WebSocket URL
                </span>
                <input
                  type="text"
                  value={draft.wsUrl}
                  onChange={(e) =>
                    setDraft((d) => ({ ...d, wsUrl: e.target.value }))
                  }
                  className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono text-xs"
                />
              </label>
              <label className="flex flex-col gap-1">
                <span className="text-[11px] font-semibold text-[#475569]">
                  MJPEG Video Server URL
                </span>
                <input
                  type="text"
                  value={draft.videoUrl}
                  onChange={(e) =>
                    setDraft((d) => ({ ...d, videoUrl: e.target.value }))
                  }
                  className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono text-xs"
                />
              </label>
              <label className="flex flex-col gap-1">
                <span className="text-[11px] font-semibold text-[#475569]">
                  Default Camera Topic
                </span>
                <input
                  type="text"
                  list="discovered-ros-topics"
                  value={draft.defaultCameraTopic}
                  onChange={(e) =>
                    setDraft((d) => ({
                      ...d,
                      defaultCameraTopic: e.target.value,
                    }))
                  }
                  className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono text-xs"
                />
              </label>
            </div>
          </section>

          {/* 3. Dynamic Drone Namespaces & ArUco Tag Mapping */}
          <section className="space-y-2">
            <div className="flex items-center justify-between">
              <h3 className="font-bold uppercase tracking-wider text-[#475569]">
                3. Drone Namespaces & ArUco IDs ({draft.drones.length}/10)
              </h3>
              <button
                type="button"
                onClick={handleAddDrone}
                disabled={draft.drones.length >= 10}
                className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-[#F1F6FC] px-2.5 py-1 text-[11px] font-bold text-[#0284C7] hover:bg-[#E3EFFC] disabled:opacity-40"
              >
                <Plus className="h-3.5 w-3.5" />
                Add Drone
              </button>
            </div>

            <div className="grid grid-cols-1 gap-1.5 sm:grid-cols-2">
              {draft.drones.map((slot, idx) => (
                <div
                  key={slot.id}
                  className="flex items-center gap-2 rounded-lg border border-[#E2EDF8] bg-[#F8FBFF] px-2.5 py-1.5"
                >
                  <span
                    className="h-3 w-3 shrink-0 rounded-full"
                    style={{ backgroundColor: slot.color }}
                  />
                  <input
                    type="text"
                    value={slot.namespace}
                    onChange={(e) => {
                      const val = e.target.value;
                      setDraft((d) => ({
                        ...d,
                        profileId: 'custom',
                        drones: d.drones.map((item, i) =>
                          i === idx ? { ...item, namespace: val } : item
                        ),
                      }));
                    }}
                    className="w-24 rounded border border-[#D6E6F7] bg-white px-2 py-0.5 font-mono text-xs font-semibold"
                    aria-label={`Drone ${idx + 1} Namespace`}
                  />
                  <span className="text-[10px] text-[#475569]">Tag</span>
                  <input
                    type="number"
                    min={0}
                    max={99}
                    value={slot.arucoId}
                    onChange={(e) => {
                      const tag = Number(e.target.value);
                      setDraft((d) => ({
                        ...d,
                        profileId: 'custom',
                        drones: d.drones.map((item, i) =>
                          i === idx ? { ...item, arucoId: tag } : item
                        ),
                      }));
                    }}
                    className="w-14 rounded border border-[#D6E6F7] bg-white px-1.5 py-0.5 font-mono tabular-nums text-xs"
                    aria-label={`Drone ${idx + 1} ArUco ID`}
                  />
                  <button
                    type="button"
                    onClick={() => handleRemoveDrone(idx)}
                    disabled={draft.drones.length <= 1}
                    className="ml-auto rounded p-1 text-slate-400 hover:bg-rose-50 hover:text-rose-600 disabled:opacity-30"
                  >
                    <Trash2 className="h-3.5 w-3.5" />
                  </button>
                </div>
              ))}
            </div>
          </section>

          {/* 4. Telemetry Topic Templates */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              4. Telemetry Topic Templates ({'{ns}'} expands per drone)
            </h3>
            <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
              {(
                [
                  ['odometry', 'Odometry / Pose Topic'],
                  ['targetPose', 'Target Setpoint Topic'],
                  ['cmdVel', 'Velocity Command Topic'],
                  ['rcCommand', 'RC PWM Command Topic'],
                  ['battery', 'Battery / Sensor Topic'],
                  ['armed', 'Arm Status Topic'],
                  ['fsmState', 'Global Swarm FSM Topic'],
                  ['originLocked', 'Origin Tag Status Topic'],
                ] as [keyof TelemetryTopicTemplates, string][]
              ).map(([key, label]) => (
                <label key={key} className="flex flex-col gap-1">
                  <span className="text-[11px] font-semibold text-[#475569]">
                    {label}
                  </span>
                  <input
                    type="text"
                    list="discovered-ros-topics"
                    value={draft.telemetryTemplates[key]}
                    onChange={(e) => updateTemplate(key, e.target.value)}
                    className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono text-xs"
                  />
                </label>
              ))}
            </div>
          </section>

          {/* 5. Command Topics / Services */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              5. Flight Command & Safety Bindings
            </h3>
            <div className="space-y-1.5">
              {(Object.keys(draft.commands) as CommandActionKey[]).map((key) => {
                const cmd = draft.commands[key];
                return (
                  <div
                    key={key}
                    className="grid grid-cols-12 items-center gap-1.5 rounded-lg border border-[#E2EDF8] bg-[#F8FBFF] p-2"
                  >
                    <span className="col-span-3 font-semibold text-[#0F172A]">
                      {cmd.label}
                    </span>
                    <select
                      value={cmd.transport}
                      onChange={(e) =>
                        updateCommandTarget(key, 'transport', e.target.value)
                      }
                      className="col-span-2 rounded border border-[#D6E6F7] bg-white px-1.5 py-1 font-mono text-[11px]"
                    >
                      <option value="topic">Topic</option>
                      <option value="service">Service</option>
                    </select>
                    <input
                      type="text"
                      list="discovered-ros-topics"
                      value={cmd.targetTemplate}
                      onChange={(e) =>
                        updateCommandTarget(key, 'targetTemplate', e.target.value)
                      }
                      className="col-span-4 rounded border border-[#D6E6F7] bg-white px-2 py-1 font-mono text-[11px]"
                    />
                    <input
                      type="text"
                      value={cmd.interfaceType}
                      onChange={(e) =>
                        updateCommandTarget(key, 'interfaceType', e.target.value)
                      }
                      className="col-span-3 rounded border border-[#D6E6F7] bg-white px-2 py-1 font-mono text-[10px] text-[#475569]"
                    />
                  </div>
                );
              })}
            </div>
          </section>

          {/* 6. JSON Dot-Notation Field Path Extractors */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              6. Dot-Notation JSON Field Extractors
            </h3>
            <div className="grid grid-cols-2 gap-2 sm:grid-cols-3">
              {(
                [
                  ['posX', 'Odom Pos X'],
                  ['posY', 'Odom Pos Y'],
                  ['posZ', 'Odom Pos Z'],
                  ['targetX', 'Target Pos X'],
                  ['targetY', 'Target Pos Y'],
                  ['targetZ', 'Target Pos Z'],
                  ['batteryVoltage', 'Battery Volts'],
                  ['armedBool', 'Armed Flag'],
                  ['fsmStateText', 'FSM String'],
                ] as [keyof FieldPathMapping, string][]
              ).map(([key, label]) => (
                <label key={key} className="flex flex-col gap-0.5">
                  <span className="text-[10px] font-semibold text-[#475569]">
                    {label}
                  </span>
                  <input
                    type="text"
                    value={draft.fieldPaths[key]}
                    onChange={(e) => updateFieldPath(key, e.target.value)}
                    className="rounded border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-1 font-mono text-[11px]"
                  />
                </label>
              ))}
            </div>
          </section>

          {/* 7. Pre-Flight Validator Endpoints */}
          <section className="space-y-2">
            <h3 className="font-bold uppercase tracking-wider text-[#475569]">
              7. Pre-Flight Validator Endpoints ({'{ns}'} expands per drone)
            </h3>
            <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
              {(
                [
                  ['preflightStatus', 'Pre-Flight Status Topic'],
                  ['preflightAck', 'Operator ACK Topic'],
                  ['preflightDryrun', 'Algo Dry-Run Topic'],
                  ['motorTest', 'Motor Test Command Topic'],
                  ['arucoDiagnostics', 'ArUco Diagnostics Topic'],
                  ['fcStatusTemplate', 'FC Status Template (Hardware)'],
                ] as [keyof ValidatorTopicConfig, string][]
              ).map(([key, label]) => (
                <label key={key} className="flex flex-col gap-1">
                  <span className="text-[11px] font-semibold text-[#475569]">
                    {label}
                  </span>
                  <input
                    type="text"
                    list="discovered-ros-topics"
                    value={draft.validatorTopics?.[key] ?? ''}
                    placeholder={
                      key === 'fcStatusTemplate' ? 'e.g. /{ns}_fc_status' : ''
                    }
                    onChange={(e) => updateValidatorTopic(key, e.target.value)}
                    className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono text-xs"
                  />
                </label>
              ))}
            </div>
          </section>
        </div>

        {/* Footer */}
        <div className="flex items-center justify-between border-t border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3">
          <button
            type="button"
            onClick={() => {
              resetTopicConfigToDefault();
              setConfigDrawerOpen(false);
            }}
            className="flex items-center gap-1.5 rounded-lg border border-[#D6E6F7] bg-white px-3 py-2 text-xs font-semibold text-[#475569] hover:text-[#0F172A]"
          >
            <RotateCcw className="h-3.5 w-3.5" />
            Reset Defaults
          </button>

          <button
            type="button"
            onClick={handleSave}
            className="flex items-center gap-1.5 rounded-lg bg-[#0284C7] px-4 py-2 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1]"
          >
            <Save className="h-3.5 w-3.5" />
            Save & Persist Mapping
          </button>
        </div>
      </div>
    </div>
  );
};
