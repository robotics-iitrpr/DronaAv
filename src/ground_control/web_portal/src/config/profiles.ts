import { DRONE_IDENTITY_PALETTE } from './constants';
import { VALIDATOR_TOPICS } from './validatorConfig';
import type {
  CommandActionKey,
  CommandBinding,
  DroneSlotConfig,
  FieldPathMapping,
  ProfileId,
  TopicConfig,
  ValidatorTopicConfig,
} from '../types/swarm';

function buildValidatorTopics(fcStatusTemplate: string): ValidatorTopicConfig {
  return {
    preflightStatus: VALIDATOR_TOPICS.preflightStatus,
    preflightAck: VALIDATOR_TOPICS.preflightAck,
    preflightDryrun: VALIDATOR_TOPICS.preflightDryrun,
    motorTest: VALIDATOR_TOPICS.motorTest,
    arucoDiagnostics: VALIDATOR_TOPICS.arucoDiagnostics,
    fcStatusTemplate,
  };
}

export function buildDroneSlots(
  count: number,
  profileId: ProfileId
): DroneSlotConfig[] {
  const clamped = Math.max(1, Math.min(10, Math.round(count)));
  return Array.from({ length: clamped }, (_, idx) => {
    const id1 = idx + 1;
    let namespace = `X3_${id1}`;
    if (profileId === 'sim_aruco_line') {
      namespace = `drone_${idx}`;
    } else if (profileId === 'hardware_pluto') {
      namespace = `d${id1}`;
    }
    return {
      id: `slot_${id1}`,
      namespace,
      arucoId: idx,
      label: `Drone ${id1}`,
      color: DRONE_IDENTITY_PALETTE[idx % DRONE_IDENTITY_PALETTE.length],
    };
  });
}

const STANDARD_ODOM_POSE_FIELDS: FieldPathMapping = {
  posX: 'pose.pose.position.x',
  posY: 'pose.pose.position.y',
  posZ: 'pose.pose.position.z',
  velX: 'twist.twist.linear.x',
  velY: 'twist.twist.linear.y',
  velZ: 'twist.twist.linear.z',
  quatX: 'pose.pose.orientation.x',
  quatY: 'pose.pose.orientation.y',
  quatZ: 'pose.pose.orientation.z',
  quatW: 'pose.pose.orientation.w',
  targetX: 'pose.position.x',
  targetY: 'pose.position.y',
  targetZ: 'pose.position.z',
  targetQuatX: 'pose.orientation.x',
  targetQuatY: 'pose.orientation.y',
  targetQuatZ: 'pose.orientation.z',
  targetQuatW: 'pose.orientation.w',
  cmdLinearX: 'linear.x',
  cmdLinearY: 'linear.y',
  cmdLinearZ: 'linear.z',
  cmdAngularZ: 'angular.z',
  rcArrayPath: 'data',
  rcRoll: 'rc_roll',
  rcPitch: 'rc_pitch',
  rcThrottle: 'rc_throttle',
  rcYaw: 'rc_yaw',
  batteryVoltage: 'data',
  sensorYawDeg: 'yaw',
  armedBool: 'data',
  fsmStateText: 'data',
};

function createBaseCommands(
  perDroneTarget: string,
  perDroneTransport: 'topic' | 'service',
  perDroneInterface: string
): Record<CommandActionKey, CommandBinding> {
  return {
    arm: {
      label: 'Global Arm',
      transport: 'topic',
      targetTemplate: '/swarm/arm',
      interfaceType: 'std_msgs/msg/Bool',
      payload: { data: true },
    },
    disarm: {
      label: 'Global Disarm',
      transport: 'topic',
      targetTemplate: '/swarm/arm',
      interfaceType: 'std_msgs/msg/Bool',
      payload: { data: false },
    },
    takeoff: {
      label: 'Takeoff',
      transport: 'topic',
      targetTemplate: '/swarm/takeoff',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
    align: {
      label: 'Align Formation',
      transport: 'topic',
      targetTemplate: '/swarm/align',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
    start_wave: {
      label: 'Start Wave',
      transport: 'topic',
      targetTemplate: '/swarm/start_wave',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
    hover_freeze: {
      label: 'Hover / Freeze',
      transport: 'topic',
      targetTemplate: '/swarm/hover_freeze',
      interfaceType: 'std_msgs/msg/Bool',
      payload: { data: true },
    },
    land: {
      label: 'Safe Land',
      transport: 'topic',
      targetTemplate: '/swarm/land',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
    per_drone_arm: {
      label: 'Per-Drone Arm',
      transport: perDroneTransport,
      targetTemplate: perDroneTarget,
      interfaceType: perDroneInterface,
      payload: { data: true },
    },
    per_drone_land: {
      label: 'Per-Drone Land',
      transport: 'topic',
      targetTemplate: '/{ns}_land',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
    per_drone_disarm: {
      label: 'Per-Drone Disarm',
      transport: perDroneTransport,
      targetTemplate: perDroneTarget,
      interfaceType: perDroneInterface,
      payload: { data: false },
    },
    estop: {
      label: 'Remote E-Stop',
      transport: 'topic',
      targetTemplate: '/swarm/emergency_stop',
      interfaceType: 'std_msgs/msg/Empty',
      payload: {},
    },
  };
}

export const PROFILE_META: Record<
  ProfileId,
  { name: string; subtitle: string }
> = {
  sim_circular_x3: {
    name: 'Simulation — Gazebo X3',
    subtitle: 'X3_1..X3_N namespaces, /target_pose (PoseStamped), /cmd_vel',
  },
  sim_aruco_line: {
    name: 'Simulation — Overhead ArUco',
    subtitle: 'drone_0..drone_N namespaces, /aruco/drone_i/odometry, /desired_state',
  },
  hardware_pluto: {
    name: 'Hardware — Pluto 1.2 Offboard',
    subtitle: 'd1..dN MagisV2 stack, /dN_odom, /dN_drone_command, /dN_arm (SetBool)',
  },
  custom: {
    name: 'Custom Operator Mapping',
    subtitle: 'User-edited ROS 2 topics, services, and JSON field paths',
  },
};

export const PRESET_PROFILES: Record<Exclude<ProfileId, 'custom'>, TopicConfig> = {
  sim_circular_x3: {
    profileId: 'sim_circular_x3',
    wsUrl: 'ws://127.0.0.1:8765',
    videoUrl: 'http://127.0.0.1:8080',
    defaultCameraTopic: '/overhead_camera/image',
    swarmCommandTopic: '/swarm/command',
    mockFaultTopic: '/swarm/mock_fault',
    drones: buildDroneSlots(4, 'sim_circular_x3'),
    telemetryTemplates: {
      odometry: '/{ns}/odometry',
      targetPose: '/{ns}/target_pose',
      cmdVel: '/{ns}/cmd_vel',
      rcCommand: '/{ns}/magis_rc',
      battery: '/{ns}/battery_v',
      armed: '/{ns}/arm',
      fsmState: '/swarm/state',
      originLocked: '/aruco/origin_locked',
    },
    validatorTopics: buildValidatorTopics(''),
    fieldPaths: { ...STANDARD_ODOM_POSE_FIELDS },
    commands: {
      ...createBaseCommands('/{ns}/arm', 'topic', 'std_msgs/msg/Bool'),
      start_wave: {
        label: 'Start / Restart Wave',
        transport: 'topic',
        targetTemplate: '/swarm/reset',
        interfaceType: 'std_msgs/msg/Empty',
        payload: {},
      },
      land: {
        label: 'Safe Land',
        transport: 'topic',
        targetTemplate: '/swarm/land',
        interfaceType: 'std_msgs/msg/Empty',
        payload: {},
      },
    },
  },

  sim_aruco_line: {
    profileId: 'sim_aruco_line',
    wsUrl: 'ws://127.0.0.1:8765',
    videoUrl: 'http://127.0.0.1:8080',
    defaultCameraTopic: '/overhead_camera/aruco_debug',
    swarmCommandTopic: '/swarm/command',
    mockFaultTopic: '/swarm/mock_fault',
    drones: buildDroneSlots(4, 'sim_aruco_line'),
    telemetryTemplates: {
      odometry: '/aruco/{ns}/odometry',
      targetPose: '/{ns}/desired_state',
      cmdVel: '/{ns}/pluto_cmd',
      rcCommand: '/{ns}/magis_rc',
      battery: '/{ns}/battery_v',
      armed: '/{ns}/enable',
      fsmState: '/swarm/status_text',
      originLocked: '/aruco/origin_locked',
    },
    validatorTopics: buildValidatorTopics(''),
    fieldPaths: {
      ...STANDARD_ODOM_POSE_FIELDS,
      targetX: 'pose.pose.position.x',
      targetY: 'pose.pose.position.y',
      targetZ: 'pose.pose.position.z',
      targetQuatX: 'pose.pose.orientation.x',
      targetQuatY: 'pose.pose.orientation.y',
      targetQuatZ: 'pose.pose.orientation.z',
      targetQuatW: 'pose.pose.orientation.w',
    },
    commands: {
      ...createBaseCommands('/{ns}/enable', 'topic', 'std_msgs/msg/Bool'),
      start_wave: {
        label: 'Start Wave',
        transport: 'topic',
        targetTemplate: '/swarm/set_task',
        interfaceType: 'std_msgs/msg/String',
        payload: { data: 'line_wave' },
      },
      land: {
        label: 'Safe Land',
        transport: 'topic',
        targetTemplate: '/swarm/set_task',
        interfaceType: 'std_msgs/msg/String',
        payload: { data: 'land' },
      },
    },
  },

  hardware_pluto: {
    profileId: 'hardware_pluto',
    wsUrl: 'ws://127.0.0.1:8765',
    videoUrl: 'http://127.0.0.1:8080',
    defaultCameraTopic: '/overhead_camera/aruco_debug',
    swarmCommandTopic: '/swarm/command',
    mockFaultTopic: '/swarm/mock_fault',
    drones: buildDroneSlots(4, 'hardware_pluto'),
    telemetryTemplates: {
      odometry: '/{ns}_odom',
      targetPose: '/{ns}_trajectory_setpoint',
      plannedPath: '/{ns}_trajectory_path',
      cmdVel: '/{ns}/cmd_vel',
      rcCommand: '/{ns}_drone_command',
      battery: '/{ns}_sensor_data',
      armed: '/{ns}_armed',
      fsmState: '/swarm/state',
      originLocked: '/aruco/origin_locked',
    },
    validatorTopics: buildValidatorTopics('/{ns}_fc_status'),
    fieldPaths: {
      ...STANDARD_ODOM_POSE_FIELDS,
      targetX: 'pose.pose.position.x',
      targetY: 'pose.pose.position.y',
      targetZ: 'pose.pose.position.z',
      targetQuatX: 'pose.pose.orientation.x',
      targetQuatY: 'pose.pose.orientation.y',
      targetQuatZ: 'pose.pose.orientation.z',
      targetQuatW: 'pose.pose.orientation.w',
      batteryVoltage: 'battery',
    },
    commands: createBaseCommands('/{ns}_arm', 'service', 'std_srvs/srv/SetBool'),
  },
};
