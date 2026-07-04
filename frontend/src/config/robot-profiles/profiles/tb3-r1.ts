import { RobotProfile } from '../types';

export const Tb3R1Profile: RobotProfile = {
  id: 'tb3-r1',
  name: 'TB3-R1',
  manufacturer: 'ROBOTIS',
  model: 'TurtleBot 3 Burger',
  description: 'TurtleBot 3 Burger differential-drive robot (simulated) with RGB-D cameras and odometry',
  imageUrl: '/images/robots/tb3-r1.png',
  urdfPath: '/robot-models/tb3/tb3_with_botbrain.urdf',

  capabilities: {
    hasCamera: true,
    hasThermalCamera: false,
    hasLidar: false, // this sim has no native lidar; scan comes from depth cameras
    hasArm: false,
    hasGripper: false,
    hasSpeaker: false,
    hasMicrophone: false,
    hasIMU: true,
    hasGPS: false,
    hasOdometry: true,
    maxLinearVelocity: 0.22, // m/s (TurtleBot 3 Burger max)
    maxAngularVelocity: 2.84, // rad/s
    batteryCapacity: 1800, // mAh (LiPo 11.1V)
    supportedModes: [], // differential drive - no quadruped/pose modes
  },

  dimensions: {
    length: 0.138, // meters
    width: 0.178, // meters
    height: 0.192, // meters
    weight: 1.0, // kg
    wheelbase: 0.16, // meters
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
    linearSpeed: 0.15,
    angularSpeed: 0.5,
    cameraQuality: 'high',
    diagnosticsEnabled: true,
  },

  // Differential drive: no quadruped stand/sit/mode actions.
  customActions: [],

  // Show ONLY the E-STOP button (emergency buttons are rendered separately in
  // robot-controls); every other transition action is hidden.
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
