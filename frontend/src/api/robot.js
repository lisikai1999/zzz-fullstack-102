import axios from 'axios'

const api = axios.create({
  baseURL: '/api',
  timeout: 30000
})

export function getRobotInfo() {
  return api.get('/robot/info')
}

export function computeFK(jointAngles) {
  return api.post('/kinematics/forward', { joint_angles: jointAngles })
}

export function computeIK(targetPose, currentAngles) {
  return api.post('/kinematics/inverse', {
    target_pose: targetPose,
    current_angles: currentAngles
  })
}

export function computeJacobian(jointAngles) {
  return api.post('/kinematics/jacobian', { joint_angles: jointAngles })
}

export function planJointTrajectory(qStart, qEnd, duration = 2.0, numPoints = 100, name = 'joint_traj') {
  return api.post('/trajectory/joint-space', {
    q_start: qStart,
    q_end: qEnd,
    duration,
    num_points: numPoints,
    name
  })
}

export function planCartesianLinear(startAngles, targetPose, duration = 2.0, numPoints = 100, name = 'cart_linear') {
  return api.post('/trajectory/cartesian-linear', {
    start_angles: startAngles,
    target_pose: targetPose,
    duration,
    num_points: numPoints,
    name
  })
}

export function planCartesianArc(startAngles, viaPose, endPose, duration = 3.0, numPoints = 150, name = 'cart_arc') {
  return api.post('/trajectory/cartesian-arc', {
    start_angles: startAngles,
    via_pose: viaPose,
    end_pose: endPose,
    duration,
    num_points: numPoints,
    name
  })
}

export function planMultiSegment(waypoints, durations = null, numPointsPerSeg = 50, name = 'multi_seg') {
  return api.post('/trajectory/multi-segment', {
    waypoints,
    durations,
    num_points_per_seg: numPointsPerSeg,
    name
  })
}

export function listTrajectories() {
  return api.get('/trajectory/list')
}

export function getTrajectory(id) {
  return api.get(`/trajectory/${id}`)
}

export function deleteTrajectory(id) {
  return api.delete(`/trajectory/${id}`)
}

export function checkCollision(jointAngles, obstacles = null, safetyMargin = 0.05) {
  return api.post('/collision/check', {
    joint_angles: jointAngles,
    obstacles,
    safety_margin: safetyMargin
  })
}

export function getObstacles() {
  return api.get('/obstacles')
}

export function savePose(name, jointAngles) {
  return api.post('/poses', { name, joint_angles: jointAngles })
}

export function listPoses() {
  return api.get('/poses')
}
