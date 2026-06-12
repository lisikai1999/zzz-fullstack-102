<template>
  <div class="charts-wrapper">
    <div class="chart-tabs">
      <el-radio-group v-model="activeChart" size="small">
        <el-radio-button value="joints">关节角度</el-radio-button>
        <el-radio-button value="velocity">关节速度</el-radio-button>
        <el-radio-button value="acceleration">关节加速度</el-radio-button>
        <el-radio-button value="ee_position">末端位置</el-radio-button>
        <el-radio-button value="distance">碰撞距离</el-radio-button>
      </el-radio-group>
    </div>
    <canvas ref="chartCanvas" class="chart-canvas"></canvas>
  </div>
</template>

<script setup>
import { ref, watch, onMounted, nextTick } from 'vue'

const props = defineProps({
  trajectory: Object,
  collisionResult: Object,
  playbackIndex: { type: Number, default: 0 }
})

const activeChart = ref('joints')
const chartCanvas = ref(null)

const JOINT_COLORS = ['#4a90d9', '#50c878', '#f5a623', '#e74c3c', '#9b59b6', '#1abc9c']
const EE_COLORS = ['#e74c3c', '#50c878', '#4a90d9']

function drawChart() {
  if (!chartCanvas.value || !props.trajectory) return
  const canvas = chartCanvas.value
  const ctx = canvas.getContext('2d')

  const rect = canvas.parentElement.getBoundingClientRect()
  canvas.width = rect.width
  canvas.height = rect.height - 40

  ctx.clearRect(0, 0, canvas.width, canvas.height)

  const pad = { top: 20, right: 20, bottom: 30, left: 60 }
  const w = canvas.width - pad.left - pad.right
  const h = canvas.height - pad.top - pad.bottom

  const times = props.trajectory.times
  if (!times || times.length === 0) return

  let datasets = []
  let labels = []
  let yLabel = ''

  if (activeChart.value === 'joints') {
    const positions = props.trajectory.positions
    for (let j = 0; j < 6; j++) {
      datasets.push(positions.map(p => p[j] * 180 / Math.PI))
      labels.push(`J${j + 1}`)
    }
    yLabel = 'Angle (°)'
  } else if (activeChart.value === 'velocity') {
    const velocities = props.trajectory.velocities
    if (!velocities) return
    for (let j = 0; j < 6; j++) {
      datasets.push(velocities.map(v => v[j] * 180 / Math.PI))
      labels.push(`J${j + 1}`)
    }
    yLabel = 'Velocity (°/s)'
  } else if (activeChart.value === 'acceleration') {
    const accs = props.trajectory.accelerations
    if (!accs) return
    for (let j = 0; j < 6; j++) {
      datasets.push(accs.map(a => a[j] * 180 / Math.PI))
      labels.push(`J${j + 1}`)
    }
    yLabel = 'Acceleration (°/s²)'
  } else if (activeChart.value === 'ee_position') {
    const ee = props.trajectory.ee_positions
    if (!ee) return
    datasets.push(ee.map(p => p[0]))
    datasets.push(ee.map(p => p[1]))
    datasets.push(ee.map(p => p[2]))
    labels = ['X', 'Y', 'Z']
    yLabel = 'Position (m)'
  } else if (activeChart.value === 'distance') {
    if (!props.collisionResult?.min_distances) return
    datasets.push(props.collisionResult.min_distances)
    labels = ['Min Distance']
    yLabel = 'Distance (m)'
  }

  if (datasets.length === 0) return

  // Find data range
  let yMin = Infinity, yMax = -Infinity
  datasets.forEach(d => {
    d.forEach(v => {
      if (v < yMin) yMin = v
      if (v > yMax) yMax = v
    })
  })
  const yRange = yMax - yMin || 1
  yMin -= yRange * 0.1
  yMax += yRange * 0.1

  const tMin = times[0]
  const tMax = times[times.length - 1]
  const tRange = tMax - tMin || 1

  // Draw axes
  ctx.strokeStyle = '#666'
  ctx.lineWidth = 1
  ctx.beginPath()
  ctx.moveTo(pad.left, pad.top)
  ctx.lineTo(pad.left, pad.top + h)
  ctx.lineTo(pad.left + w, pad.top + h)
  ctx.stroke()

  // Y-axis label
  ctx.save()
  ctx.fillStyle = '#aaa'
  ctx.font = '11px sans-serif'
  ctx.translate(12, pad.top + h / 2)
  ctx.rotate(-Math.PI / 2)
  ctx.textAlign = 'center'
  ctx.fillText(yLabel, 0, 0)
  ctx.restore()

  // Axis ticks
  ctx.fillStyle = '#999'
  ctx.font = '10px sans-serif'
  ctx.textAlign = 'right'
  for (let i = 0; i <= 4; i++) {
    const yVal = yMin + (yRange * 1.2) * i / 4
    const yPx = pad.top + h - (yVal - yMin) / (yMax - yMin) * h
    ctx.fillText(yVal.toFixed(1), pad.left - 5, yPx + 3)
    ctx.strokeStyle = '#333'
    ctx.beginPath()
    ctx.moveTo(pad.left, yPx)
    ctx.lineTo(pad.left + w, yPx)
    ctx.stroke()
  }

  ctx.textAlign = 'center'
  for (let i = 0; i <= 4; i++) {
    const tVal = tMin + tRange * i / 4
    const xPx = pad.left + (tVal - tMin) / tRange * w
    ctx.fillText(tVal.toFixed(2) + 's', xPx, pad.top + h + 15)
  }

  // Draw safety margin line for distance chart
  if (activeChart.value === 'distance') {
    const safetyY = pad.top + h - (0.05 - yMin) / (yMax - yMin) * h
    ctx.strokeStyle = '#ff4444'
    ctx.lineWidth = 1.5
    ctx.setLineDash([5, 5])
    ctx.beginPath()
    ctx.moveTo(pad.left, safetyY)
    ctx.lineTo(pad.left + w, safetyY)
    ctx.stroke()
    ctx.setLineDash([])
    ctx.fillStyle = '#ff4444'
    ctx.font = '10px sans-serif'
    ctx.textAlign = 'left'
    ctx.fillText('Safety Margin', pad.left + 5, safetyY - 5)
  }

  // Draw datasets
  const colors = activeChart.value === 'ee_position' ? EE_COLORS :
                 activeChart.value === 'distance' ? ['#f5a623'] : JOINT_COLORS

  datasets.forEach((data, di) => {
    ctx.strokeStyle = colors[di % colors.length]
    ctx.lineWidth = 1.5
    ctx.beginPath()
    for (let i = 0; i < data.length; i++) {
      const x = pad.left + (times[i] - tMin) / tRange * w
      const y = pad.top + h - (data[i] - yMin) / (yMax - yMin) * h
      if (i === 0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    }
    ctx.stroke()
  })

  // Playback cursor
  if (props.playbackIndex > 0 && props.playbackIndex < times.length) {
    const cursorX = pad.left + (times[props.playbackIndex] - tMin) / tRange * w
    ctx.strokeStyle = '#ffffff'
    ctx.lineWidth = 1
    ctx.setLineDash([3, 3])
    ctx.beginPath()
    ctx.moveTo(cursorX, pad.top)
    ctx.lineTo(cursorX, pad.top + h)
    ctx.stroke()
    ctx.setLineDash([])
  }

  // Collision points (red dots on distance chart)
  if (activeChart.value === 'distance' && props.collisionResult?.collision_points) {
    ctx.fillStyle = '#ff0000'
    props.collisionResult.collision_points.forEach(cp => {
      const x = pad.left + (cp.time - tMin) / tRange * w
      const y = pad.top + h - (cp.min_distance - yMin) / (yMax - yMin) * h
      ctx.beginPath()
      ctx.arc(x, y, 4, 0, Math.PI * 2)
      ctx.fill()
    })
  }

  // Legend
  ctx.font = '10px sans-serif'
  ctx.textAlign = 'left'
  const legendX = pad.left + 10
  labels.forEach((label, i) => {
    const ly = pad.top + 10 + i * 14
    ctx.fillStyle = colors[i % colors.length]
    ctx.fillRect(legendX, ly - 4, 12, 3)
    ctx.fillStyle = '#ccc'
    ctx.fillText(label, legendX + 16, ly)
  })
}

watch([() => props.trajectory, () => props.collisionResult, activeChart, () => props.playbackIndex], () => {
  nextTick(drawChart)
}, { deep: true })

onMounted(() => {
  nextTick(drawChart)
  window.addEventListener('resize', drawChart)
})
</script>

<style scoped>
.charts-wrapper {
  height: 100%;
  display: flex;
  flex-direction: column;
  background: #1e1e2e;
  padding: 8px;
}

.chart-tabs {
  margin-bottom: 6px;
}

.chart-canvas {
  flex: 1;
  width: 100%;
}
</style>
