<template>
  <div class="control-panel-inner">
    <!-- Joint Control -->
    <el-card class="section-card">
      <template #header>
        <span>关节角度控制</span>
      </template>
      <div v-for="(_, i) in 6" :key="i" class="joint-control">
        <div class="joint-label">
          <span>J{{ i }}</span>
          <el-tag size="small" :type="singularity?.is_singular ? 'danger' : ''">
            {{ jointDegrees[i - 1].toFixed(1) }}°
          </el-tag>
        </div>
        <el-slider
          :model-value="jointDegrees[i - 1]"
          :min="-180"
          :max="180"
          :step="1"
          :format-tooltip="v => v.toFixed(0) + '°'"
          @update:model-value="v => updateJoint(i - 1, v)"
        />
      </div>
    </el-card>

    <!-- End-Effector Pose Display -->
    <el-card class="section-card">
      <template #header>
        <span>末端位姿</span>
        <el-tag v-if="singularity?.is_singular" type="danger" size="small" class="sing-tag">
          奇异位形!
        </el-tag>
      </template>
      <div v-if="eePose" class="pose-display">
        <div class="pose-row">
          <span class="pose-label">X:</span>
          <span>{{ eePose.position.x.toFixed(4) }} m</span>
        </div>
        <div class="pose-row">
          <span class="pose-label">Y:</span>
          <span>{{ eePose.position.y.toFixed(4) }} m</span>
        </div>
        <div class="pose-row">
          <span class="pose-label">Z:</span>
          <span>{{ eePose.position.z.toFixed(4) }} m</span>
        </div>
        <el-divider />
        <div class="pose-row">
          <span class="pose-label">Roll:</span>
          <span>{{ (eePose.orientation.roll * 180 / Math.PI).toFixed(2) }}°</span>
        </div>
        <div class="pose-row">
          <span class="pose-label">Pitch:</span>
          <span>{{ (eePose.orientation.pitch * 180 / Math.PI).toFixed(2) }}°</span>
        </div>
        <div class="pose-row">
          <span class="pose-label">Yaw:</span>
          <span>{{ (eePose.orientation.yaw * 180 / Math.PI).toFixed(2) }}°</span>
        </div>
        <div class="pose-row" v-if="singularity">
          <span class="pose-label">可操作度:</span>
          <span :class="{ 'text-danger': singularity.is_singular }">
            {{ singularity.manipulability.toFixed(6) }}
          </span>
        </div>
      </div>
    </el-card>

    <!-- Trajectory Planning -->
    <el-card class="section-card">
      <template #header><span>轨迹规划</span></template>
      <el-form label-position="top" size="small">
        <el-form-item label="规划类型">
          <el-select v-model="trajType" style="width: 100%">
            <el-option label="关节空间 (五次多项式)" value="joint" />
            <el-option label="笛卡尔直线" value="linear" />
            <el-option label="笛卡尔圆弧" value="arc" />
            <el-option label="多段关节轨迹" value="multi" />
          </el-select>
        </el-form-item>

        <!-- Target angles (used by joint/linear/arc) -->
        <el-form-item :label="targetLabel">
          <div class="target-angles">
            <el-input-number
              v-for="(_, i) in 6"
              :key="'t' + i"
              v-model="targetAngles[i]"
              :min="-180"
              :max="180"
              :step="5"
              size="small"
              controls-position="right"
            />
          </div>
        </el-form-item>

        <!-- Via point for arc -->
        <el-form-item v-if="trajType === 'arc'" label="途经点关节角 (°)">
          <div class="target-angles">
            <el-input-number
              v-for="(_, i) in 6"
              :key="'v' + i"
              v-model="viaAngles[i]"
              :min="-180"
              :max="180"
              :step="5"
              size="small"
              controls-position="right"
            />
          </div>
        </el-form-item>

        <!-- Extra waypoint for multi-segment -->
        <template v-if="trajType === 'multi'">
          <el-form-item label="中间点1 (°)">
            <div class="target-angles">
              <el-input-number
                v-for="(_, i) in 6"
                :key="'w1' + i"
                v-model="waypoint1[i]"
                :min="-180"
                :max="180"
                :step="5"
                size="small"
                controls-position="right"
              />
            </div>
          </el-form-item>
          <el-form-item label="中间点2 (°)">
            <div class="target-angles">
              <el-input-number
                v-for="(_, i) in 6"
                :key="'w2' + i"
                v-model="waypoint2[i]"
                :min="-180"
                :max="180"
                :step="5"
                size="small"
                controls-position="right"
              />
            </div>
          </el-form-item>
        </template>

        <el-form-item label="运动时间 (s)">
          <el-input-number v-model="duration" :min="0.5" :max="10" :step="0.5" />
        </el-form-item>

        <el-form-item label="采样点数">
          <el-input-number v-model="numPoints" :min="20" :max="500" :step="10" />
        </el-form-item>

        <el-button type="primary" @click="planTrajectory" :loading="planning" style="width: 100%">
          规划轨迹
        </el-button>

        <div v-if="planError" class="plan-error">{{ planError }}</div>
      </el-form>
    </el-card>

    <!-- Playback Controls -->
    <el-card class="section-card" v-if="trajectory">
      <template #header><span>轨迹回放</span></template>
      <div class="playback-controls">
        <el-button-group>
          <el-button @click="$emit('reset')">复位</el-button>
          <el-button v-if="!isPlaying" type="success" @click="$emit('play')">播放</el-button>
          <el-button v-else type="warning" @click="$emit('pause')">暂停</el-button>
        </el-button-group>
        <div class="traj-info">
          <el-tag type="info" size="small">{{ trajectory.type }}</el-tag>
          <el-tag type="success" size="small">{{ trajectory.duration?.toFixed(1) }}s</el-tag>
          <el-tag type="info" size="small">{{ trajectory.positions?.length }} pts</el-tag>
        </div>
        <div v-if="collisionInfo" class="collision-info">
          <el-tag :type="collisionInfo.has_any_collision ? 'danger' : 'success'" size="small">
            {{ collisionInfo.has_any_collision
              ? `碰撞: ${collisionInfo.num_violations}/${collisionInfo.total_points} 点`
              : '无碰撞' }}
          </el-tag>
        </div>
      </div>
    </el-card>
  </div>
</template>

<script setup>
import { ref, computed, watch } from 'vue'
import { ElMessage } from 'element-plus'
import {
  planJointTrajectory, planCartesianLinear, planCartesianArc,
  planMultiSegment, computeFK
} from '../api/robot.js'

const props = defineProps({
  jointAngles: Array,
  eePose: Object,
  singularity: Object,
  trajectory: Object,
  isPlaying: Boolean,
  collisionInfo: Object
})

const emit = defineEmits(['update:joint-angles', 'plan-trajectory', 'play', 'pause', 'reset'])

const jointDegrees = ref([0, 0, 0, 0, 0, 0])
const targetAngles = ref([45, -30, 60, 0, 45, 0])
const viaAngles = ref([20, -15, 30, 0, 20, 0])
const waypoint1 = ref([20, -10, 25, 0, 15, 0])
const waypoint2 = ref([35, -20, 45, 0, 30, 0])
const trajType = ref('joint')
const duration = ref(2.0)
const numPoints = ref(100)
const planning = ref(false)
const planError = ref('')

const targetLabel = computed(() => {
  if (trajType.value === 'multi') return '终点关节角 (°)'
  return '目标关节角 (°)'
})

watch(() => props.jointAngles, (val) => {
  if (val) jointDegrees.value = val.map(a => a * 180 / Math.PI)
}, { immediate: true, deep: true })

function updateJoint(index, degrees) {
  jointDegrees.value[index] = degrees
  const radians = jointDegrees.value.map(d => d * Math.PI / 180)
  emit('update:joint-angles', radians)
}

async function planTrajectory() {
  planning.value = true
  planError.value = ''
  try {
    const startRad = props.jointAngles
    if (!startRad || startRad.length !== 6) {
      throw new Error('起始关节角无效，请先调整关节位置')
    }
    const endRad = targetAngles.value.map(d => d * Math.PI / 180)
    let res

    if (trajType.value === 'joint') {
      res = await planJointTrajectory(startRad, endRad, duration.value, numPoints.value)
    } else if (trajType.value === 'linear') {
      let fkRes
      try {
        fkRes = await computeFK(endRad)
      } catch (e) {
        throw new Error('目标关节角对应的末端位姿计算失败，请检查目标角度是否在限位范围内')
      }
      const targetMatrix = fkRes.data.ee_pose.matrix
      res = await planCartesianLinear(startRad, targetMatrix, duration.value, numPoints.value)
    } else if (trajType.value === 'arc') {
      const viaRad = viaAngles.value.map(d => d * Math.PI / 180)
      let fkVia, fkEnd
      try {
        fkVia = await computeFK(viaRad)
        fkEnd = await computeFK(endRad)
      } catch (e) {
        throw new Error('途经点或终点正运动学计算失败，请检查角度值')
      }
      // Validate: three points must not be collinear for arc
      const p1 = fkVia.data.ee_pose.position
      const p2 = fkEnd.data.ee_pose.position
      res = await planCartesianArc(
        startRad,
        fkVia.data.ee_pose.matrix,
        fkEnd.data.ee_pose.matrix,
        duration.value,
        numPoints.value
      )
    } else if (trajType.value === 'multi') {
      const wp1Rad = waypoint1.value.map(d => d * Math.PI / 180)
      const wp2Rad = waypoint2.value.map(d => d * Math.PI / 180)
      const waypoints = [startRad, wp1Rad, wp2Rad, endRad]
      const segDuration = duration.value / 3
      res = await planMultiSegment(waypoints, [segDuration, segDuration, segDuration], Math.round(numPoints.value / 3))
    }

    if (res && res.data) {
      emit('plan-trajectory', {
        trajectory: res.data.trajectory,
        collision: res.data.collision
      })
      // Notify about collision results
      const coll = res.data.collision
      if (coll && coll.has_any_collision) {
        ElMessage.warning({
          message: `轨迹规划完成，但有 ${coll.num_violations}/${coll.total_points} 个点存在碰撞风险`,
          duration: 4000
        })
      } else {
        ElMessage.success({ message: '轨迹规划成功，无碰撞', duration: 2000 })
      }
    }
  } catch (e) {
    console.error('Planning failed:', e)
    let msg = '轨迹规划失败'
    if (e.response) {
      const status = e.response.status
      const detail = e.response.data?.detail
      if (status === 400) {
        msg = `参数错误: ${detail || '请检查输入参数'}`
      } else if (status === 404) {
        msg = '无法找到逆运动学解 — 目标位姿可能超出工作空间，请调整目标角度'
      } else if (status === 422) {
        msg = '请求格式错误，请检查所有输入是否为有效数字'
      } else if (status >= 500) {
        msg = `服务器内部错误: ${detail || '请检查后端是否正常运行'}`
      } else {
        msg = detail || `请求失败 (${status})`
      }
    } else if (e.code === 'ECONNABORTED' || e.message?.includes('timeout')) {
      msg = '请求超时 — 采样点过多或路径过长，请减少采样点数或缩短时间'
    } else if (e.code === 'ERR_NETWORK' || e.message?.includes('Network')) {
      msg = '网络错误 — 无法连接后端服务，请确认后端已启动 (端口 8000)'
    } else if (e.message) {
      msg = e.message
    }
    planError.value = msg
    ElMessage.error({ message: msg, duration: 5000 })
  } finally {
    planning.value = false
  }
}
</script>

<style scoped>
.control-panel-inner {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.section-card {
  font-size: 13px;
}

.section-card :deep(.el-card__header) {
  padding: 10px 16px;
  font-weight: 600;
  font-size: 14px;
  display: flex;
  align-items: center;
  justify-content: space-between;
}

.section-card :deep(.el-card__body) {
  padding: 12px 16px;
}

.joint-control {
  margin-bottom: 8px;
}

.joint-label {
  display: flex;
  justify-content: space-between;
  align-items: center;
  margin-bottom: 2px;
  font-size: 12px;
}

.pose-display {
  font-size: 13px;
}

.pose-row {
  display: flex;
  justify-content: space-between;
  padding: 3px 0;
}

.pose-label {
  font-weight: 500;
  color: #606266;
}

.target-angles {
  display: grid;
  grid-template-columns: 1fr 1fr 1fr;
  gap: 6px;
}

.playback-controls {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.traj-info {
  display: flex;
  gap: 6px;
  flex-wrap: wrap;
}

.collision-info {
  margin-top: 4px;
}

.text-danger {
  color: #f56c6c;
  font-weight: bold;
}

.sing-tag {
  margin-left: auto;
}

.plan-error {
  color: #f56c6c;
  font-size: 12px;
  margin-top: 8px;
}
</style>
