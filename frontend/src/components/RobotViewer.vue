<template>
  <div ref="container" class="robot-viewer"></div>
</template>

<script setup>
import { ref, onMounted, onBeforeUnmount, watch } from 'vue'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'

const props = defineProps({
  jointAngles: { type: Array, default: () => [0, 0, 0, 0, 0, 0] },
  trajectory: { type: Object, default: null },
  collisionResult: { type: Object, default: null },
  obstacles: { type: Array, default: () => [] },
  playbackIndex: { type: Number, default: 0 }
})

const container = ref(null)
let scene, camera, renderer, controls
let robotGroup, trajectoryLine, collisionMarkers
let linkMeshes = []
let jointMeshes = []
let animationId = null

// DH parameters (must match backend)
const DH_PARAMS = [
  { d: 0.4, a: 0.025, alpha: -Math.PI / 2 },
  { d: 0, a: 0.455, alpha: 0 },
  { d: 0, a: 0.035, alpha: -Math.PI / 2 },
  { d: 0.42, a: 0, alpha: Math.PI / 2 },
  { d: 0, a: 0, alpha: -Math.PI / 2 },
  { d: 0.08, a: 0, alpha: 0 }
]

const LINK_COLORS = [0x4a90d9, 0x50c878, 0xf5a623, 0xe74c3c, 0x9b59b6, 0x1abc9c]

function dhMatrix(theta, d, a, alpha) {
  const ct = Math.cos(theta), st = Math.sin(theta)
  const ca = Math.cos(alpha), sa = Math.sin(alpha)
  const m = new THREE.Matrix4()
  m.set(
    ct, -st * ca, st * sa, a * ct,
    st, ct * ca, -ct * sa, a * st,
    0, sa, ca, d,
    0, 0, 0, 1
  )
  return m
}

function initScene() {
  scene = new THREE.Scene()
  scene.background = new THREE.Color(0x1a1a2e)

  camera = new THREE.PerspectiveCamera(50, container.value.clientWidth / container.value.clientHeight, 0.01, 100)
  camera.position.set(1.5, 1.2, 1.5)

  renderer = new THREE.WebGLRenderer({ antialias: true })
  renderer.setSize(container.value.clientWidth, container.value.clientHeight)
  renderer.setPixelRatio(window.devicePixelRatio)
  renderer.shadowMap.enabled = true
  container.value.appendChild(renderer.domElement)

  controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true
  controls.target.set(0, 0.4, 0)

  // Lights
  const ambient = new THREE.AmbientLight(0xffffff, 0.4)
  scene.add(ambient)
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.8)
  dirLight.position.set(3, 5, 3)
  dirLight.castShadow = true
  scene.add(dirLight)
  const hemi = new THREE.HemisphereLight(0x87ceeb, 0x362d26, 0.3)
  scene.add(hemi)

  // Ground
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(4, 4),
    new THREE.MeshLambertMaterial({ color: 0x2c2c3e })
  )
  ground.rotation.x = -Math.PI / 2
  ground.receiveShadow = true
  scene.add(ground)

  // Grid
  const grid = new THREE.GridHelper(4, 20, 0x444466, 0x333355)
  scene.add(grid)

  // Axes
  const axes = new THREE.AxesHelper(0.3)
  scene.add(axes)

  // Robot group
  robotGroup = new THREE.Group()
  scene.add(robotGroup)

  // Base
  const baseMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(0.1, 0.12, 0.05, 32),
    new THREE.MeshPhongMaterial({ color: 0x333333 })
  )
  baseMesh.position.y = 0.025
  robotGroup.add(baseMesh)

  buildRobot()
  buildObstacles()
}

function buildRobot() {
  linkMeshes.forEach(m => robotGroup.remove(m))
  jointMeshes.forEach(m => robotGroup.remove(m))
  linkMeshes = []
  jointMeshes = []

  for (let i = 0; i < 6; i++) {
    const jointMesh = new THREE.Mesh(
      new THREE.SphereGeometry(0.04, 16, 16),
      new THREE.MeshPhongMaterial({ color: 0xffcc00, emissive: 0x332200 })
    )
    jointMeshes.push(jointMesh)
    robotGroup.add(jointMesh)

    const linkMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(0.025, 0.03, 1, 12),
      new THREE.MeshPhongMaterial({ color: LINK_COLORS[i], shininess: 80 })
    )
    linkMesh.castShadow = true
    linkMeshes.push(linkMesh)
    robotGroup.add(linkMesh)
  }

  // End-effector
  const eeMesh = new THREE.Mesh(
    new THREE.ConeGeometry(0.03, 0.06, 8),
    new THREE.MeshPhongMaterial({ color: 0xff4444, emissive: 0x330000 })
  )
  linkMeshes.push(eeMesh)
  robotGroup.add(eeMesh)

  updateRobotPose(props.jointAngles)
}

function updateRobotPose(angles) {
  let T = new THREE.Matrix4()
  T.identity()

  const positions = [new THREE.Vector3(0, 0, 0)]

  for (let i = 0; i < 6; i++) {
    const dh = DH_PARAMS[i]
    const Ai = dhMatrix(angles[i], dh.d, dh.a, dh.alpha)
    T.multiply(Ai)

    const pos = new THREE.Vector3()
    pos.setFromMatrixPosition(T)
    positions.push(pos)

    // Joint sphere
    if (jointMeshes[i]) {
      jointMeshes[i].position.copy(pos)
    }
  }

  // Update links (capsule-like cylinders between consecutive joints)
  for (let i = 0; i < 6; i++) {
    const p1 = positions[i]
    const p2 = positions[i + 1]
    const mid = new THREE.Vector3().addVectors(p1, p2).multiplyScalar(0.5)
    const dir = new THREE.Vector3().subVectors(p2, p1)
    const len = dir.length()

    if (linkMeshes[i] && len > 0.001) {
      linkMeshes[i].position.copy(mid)
      linkMeshes[i].scale.set(1, len, 1)
      linkMeshes[i].quaternion.setFromUnitVectors(
        new THREE.Vector3(0, 1, 0),
        dir.normalize()
      )
      linkMeshes[i].visible = true
    } else if (linkMeshes[i]) {
      linkMeshes[i].visible = false
    }
  }

  // End effector
  if (linkMeshes[6]) {
    const eePos = positions[6]
    linkMeshes[6].position.copy(eePos)
    const eeDir = new THREE.Vector3()
    eeDir.setFromMatrixColumn(T, 2)
    linkMeshes[6].quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), eeDir)
  }
}

function buildObstacles() {
  // Remove old
  scene.children.filter(c => c.userData.isObstacle).forEach(c => scene.remove(c))

  props.obstacles.forEach(obs => {
    let mesh
    if (obs.type === 'sphere') {
      mesh = new THREE.Mesh(
        new THREE.SphereGeometry(obs.radius, 24, 24),
        new THREE.MeshPhongMaterial({ color: 0xff6666, transparent: true, opacity: 0.5 })
      )
      mesh.position.set(...obs.center)
    } else if (obs.type === 'box') {
      const he = obs.half_extents
      mesh = new THREE.Mesh(
        new THREE.BoxGeometry(he[0] * 2, he[1] * 2, he[2] * 2),
        new THREE.MeshPhongMaterial({ color: 0x6666ff, transparent: true, opacity: 0.5 })
      )
      mesh.position.set(...obs.center)
    }
    if (mesh) {
      mesh.userData.isObstacle = true
      scene.add(mesh)
    }
  })
}

function updateTrajectoryVisualization() {
  if (trajectoryLine) {
    scene.remove(trajectoryLine)
    trajectoryLine = null
  }
  if (collisionMarkers) {
    collisionMarkers.forEach(m => scene.remove(m))
    collisionMarkers = []
  }

  if (!props.trajectory || !props.trajectory.ee_positions) return

  const points = props.trajectory.ee_positions.map(p => new THREE.Vector3(p[0], p[1], p[2]))

  // Color segments based on collision
  const colors = []
  const collisionPoints = props.collisionResult?.collision_points || []
  const collisionIndices = new Set(collisionPoints.map(cp => cp.index))

  for (let i = 0; i < points.length; i++) {
    if (collisionIndices.has(i)) {
      colors.push(1, 0, 0)  // Red for collision
    } else {
      colors.push(0, 1, 0.5)  // Cyan for safe
    }
  }

  const geometry = new THREE.BufferGeometry().setFromPoints(points)
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3))

  const material = new THREE.LineBasicMaterial({ vertexColors: true, linewidth: 2 })
  trajectoryLine = new THREE.Line(geometry, material)
  scene.add(trajectoryLine)

  // Add red spheres at collision points
  collisionMarkers = []
  collisionPoints.forEach(cp => {
    const eePos = props.trajectory.ee_positions[cp.index]
    if (eePos) {
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(0.015, 8, 8),
        new THREE.MeshBasicMaterial({ color: 0xff0000 })
      )
      marker.position.set(eePos[0], eePos[1], eePos[2])
      scene.add(marker)
      collisionMarkers.push(marker)
    }
  })
}

function animate() {
  animationId = requestAnimationFrame(animate)
  controls.update()
  renderer.render(scene, camera)
}

function onResize() {
  if (!container.value) return
  camera.aspect = container.value.clientWidth / container.value.clientHeight
  camera.updateProjectionMatrix()
  renderer.setSize(container.value.clientWidth, container.value.clientHeight)
}

watch(() => props.jointAngles, (val) => {
  updateRobotPose(val)
}, { deep: true })

watch(() => props.trajectory, () => {
  updateTrajectoryVisualization()
}, { deep: true })

watch(() => props.collisionResult, () => {
  updateTrajectoryVisualization()
}, { deep: true })

watch(() => props.obstacles, () => {
  buildObstacles()
}, { deep: true })

watch(() => props.playbackIndex, () => {
  if (props.trajectory && props.trajectory.positions) {
    const idx = props.playbackIndex
    if (idx < props.trajectory.positions.length) {
      updateRobotPose(props.trajectory.positions[idx])
    }
  }
})

onMounted(() => {
  initScene()
  animate()
  window.addEventListener('resize', onResize)
})

onBeforeUnmount(() => {
  if (animationId) cancelAnimationFrame(animationId)
  window.removeEventListener('resize', onResize)
  renderer?.dispose()
})
</script>

<style scoped>
.robot-viewer {
  width: 100%;
  height: 100%;
  min-height: 400px;
}
</style>
