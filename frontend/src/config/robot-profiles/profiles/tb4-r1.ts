import { RobotProfile } from '../types';

export const Tb4R1Profile: RobotProfile = {
  id: 'tb4-r1',
  name: 'TB4-R1',
  manufacturer: 'Clearpath / iRobot',
  model: 'TurtleBot 4',
  description: 'TurtleBot 4 differential-drive robot (simulated) with 2D lidar, RGB-D cameras and odometry',
  imageUrl: '/images/robots/tb4-r1.png',
  urdfPath: '/robot-models/tb4/tb4_with_botbrain.urdf',

  capabilities: {
    hasCamera: true,
    hasThermalCamera: false,
    hasLidar: true,
    hasArm: false,
    hasGripper: false,
    hasSpeaker: false,
    hasMicrophone: false,
    hasIMU: true,
    hasGPS: false,
    hasOdometry: true,
    maxLinearVelocity: 0.46, // m/s (TurtleBot 4 max)
    maxAngularVelocity: 1.9, // rad/s
    batteryCapacity: 26000, // mAh (Create 3 base)
    supportedModes: [], // differential drive - no quadruped/pose modes
  },

  dimensions: {
    length: 0.34, // meters
    width: 0.34, // meters (circular base)
    height: 0.35, // meters
    weight: 4, // kg
    wheelbase: 0.23, // meters
  },

  topics: {
    velocity: 'cmd_vel_joy',
    velocityNipple: 'cmd_vel_nipple',
    temperature: 'imu_temp',
    battery: 'battery',
    laserScan: 'scan',
    odometry: 'odom',
    listener: 'listener',
    map: 'map',
    jointStates: 'joint_states',
    camera: 'compressed_camera',
    sportModeState: '', // no sport-mode state on a diff-drive robot
    robotStatus: 'robot_status',
    thermal: '', // no thermal camera
    rgb: '', // no dedicated rgb viz topic
    goalPose: 'goal_pose',
    cancelGoal: 'cancel_goal',
    diagnostics: 'diagnostic_stats',
  },

  services: {
    prompt: 'rosa_prompt',
    antiCollision: 'obstacle_avoidance',
    light: 'light_control',
    stop: 'emergency_stop',
    pose: 'pose',
    mode: 'mode',
    talk: 'talk',
    delivery: 'delivery_control',
  },

  defaultSettings: {
    linearSpeed: 0.3,
    angularSpeed: 0.5,
    cameraQuality: 'high',
    diagnosticsEnabled: true,
  },

  // Differential drive: no quadruped stand/sit/mode actions.
  customActions: [],

  // Show ONLY the E-STOP button. The emergency buttons (emergencyOn/emergencyOff)
  // are rendered separately in robot-controls; every other transition action is
  // hidden so the TurtleBot 4 control panel exposes just the emergency stop.
  hiddenActions: [
    'getUp',
    'getDown',
    'balanceStand',
    'jointLock',
    'lightOn',
    'lightOff',
    'antiCollisionOn',
    'antiCollisionOff',
    'poseOn',
    'poseOff',
    'hello',
    'stopMove',
    'sit',
    'riseSit',
    'stretch',
    'dance',
    'prompt',
    'damping',
    'zeroTorque',
  ],
};
