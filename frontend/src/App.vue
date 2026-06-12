<template>
  <el-container class="app-container">
    <el-header class="app-header">
      <h1>6-DOF 串联机器人运动学与轨迹规划</h1>
    </el-header>
    <el-container>
      <el-aside width="380px" class="control-panel">
        <ControlPanel
          :joint-angles="jointAngles"
          :ee-pose="eePose"
          :singularity="singularity"
          :trajectory="currentTrajectory"
          :is-playing="isPlaying"
          :collision-info="collisionResult"
          @update:joint-angles="onJointAnglesChange"
          @plan-trajectory="onPlanTrajectory"
          @play="startPlayback"
          @pause="pausePlayback"
          @reset="resetPlayback"
        />
      </el-aside>
      <el-main class="main-content">
        <div class="viewer-container">
          <RobotViewer
            ref="viewer"
            :joint-angles="displayAngles"
            :trajectory="currentTrajectory"
            :collision-result="collisionResult"
            :obstacles="obstacles"
            :playback-index="playbackIndex"
          />
        </div>
        <div class="charts-container">
          <TrajectoryCharts
            :trajectory="currentTrajectory"
            :collision-result="collisionResult"
            :playback-index="playbackIndex"
          />
        </div>
      </el-main>
    </el-container>
  </el-container>
</template>

<script setup>
import { ref, reactive, computed, onMounted } from 'vue'
import RobotViewer from './components/RobotViewer.vue'
import ControlPanel from './components/ControlPanel.vue'
import TrajectoryCharts from './components/TrajectoryCharts.vue'
import { computeFK, getObstacles } from './api/robot.js'

const jointAngles = ref([0, 0, 0, 0, 0, 0])
const eePose = ref(null)
const singularity = ref(null)
const currentTrajectory = ref(null)
const collisionResult = ref(null)
const obstacles = ref([])
const isPlaying = ref(false)
const playbackIndex = ref(0)
let playbackTimer = null

const displayAngles = computed(() => {
  if (isPlaying.value && currentTrajectory.value) {
    const positions = currentTrajectory.value.positions
    if (playbackIndex.value < positions.length) {
      return positions[playbackIndex.value]
    }
  }
  return jointAngles.value
})

async function onJointAnglesChange(angles) {
  jointAngles.value = [...angles]
  try {
    const res = await computeFK(angles)
    eePose.value = res.data.ee_pose
    singularity.value = res.data.singularity
  } catch (e) {
    console.error('FK error:', e)
  }
}

function onPlanTrajectory({ trajectory, collision }) {
  currentTrajectory.value = trajectory
  collisionResult.value = collision
  playbackIndex.value = 0
  isPlaying.value = false
}

function startPlayback() {
  if (!currentTrajectory.value) return
  isPlaying.value = true
  const positions = currentTrajectory.value.positions
  const dt = (currentTrajectory.value.duration / positions.length) * 1000

  playbackTimer = setInterval(() => {
    if (playbackIndex.value >= positions.length - 1) {
      pausePlayback()
      return
    }
    playbackIndex.value++
  }, dt)
}

function pausePlayback() {
  isPlaying.value = false
  if (playbackTimer) {
    clearInterval(playbackTimer)
    playbackTimer = null
  }
}

function resetPlayback() {
  pausePlayback()
  playbackIndex.value = 0
}

onMounted(async () => {
  await onJointAnglesChange(jointAngles.value)
  try {
    const res = await getObstacles()
    obstacles.value = res.data.obstacles
  } catch (e) {
    console.error('Failed to load obstacles:', e)
  }
})
</script>

<style>
* {
  margin: 0;
  padding: 0;
  box-sizing: border-box;
}

html, body, #app {
  height: 100%;
  font-family: 'Helvetica Neue', Arial, sans-serif;
}

.app-container {
  height: 100vh;
}

.app-header {
  background: #1a1a2e;
  color: #eee;
  display: flex;
  align-items: center;
  height: 56px;
  padding: 0 20px;
}

.app-header h1 {
  font-size: 18px;
  font-weight: 500;
}

.control-panel {
  background: #f5f7fa;
  overflow-y: auto;
  border-right: 1px solid #e4e7ed;
  padding: 16px;
}

.main-content {
  display: flex;
  flex-direction: column;
  padding: 0;
  overflow: hidden;
}

.viewer-container {
  flex: 1;
  min-height: 400px;
  position: relative;
}

.charts-container {
  height: 280px;
  border-top: 1px solid #e4e7ed;
  overflow: hidden;
}
</style>
