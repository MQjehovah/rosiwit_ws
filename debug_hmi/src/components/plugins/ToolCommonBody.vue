<template>
  <div class="tool-body common-body">
    <div class="common-section">
      <div class="common-title">任务</div>
      <div class="tool-row">
        <select v-model="selectedTaskId" class="tool-select tool-grow">
          <option value="">选择任务…</option>
          <option v-for="t in tasks" :key="taskKey(t)" :value="taskKey(t)">
            {{ taskLabel(t) }}
          </option>
        </select>
        <button
          class="btn tiny"
          :disabled="tasksLoading || serviceBusy"
          title="调用通用服务 /task/list"
          @click="doRefreshTasks"
        >
          {{ tasksLoading ? '读取中…' : '刷新' }}
        </button>
      </div>
      <div v-if="selectedTask" class="tool-meta">
        地图：{{ taskMapName(selectedTask) || '—' }} · 模式：{{ selectedTask.mode || '—' }} · 速度：{{
          selectedTask.walk_speed_level || '—'
        }}
      </div>
      <p v-if="tasksError" class="tool-note warn-text">{{ tasksError }}</p>
      <div class="tool-grid2">
        <button
          class="btn"
          :disabled="!selectedTask || serviceBusy"
          title="调用通用服务 /task/start，启动选中的任务"
          @click="doStartTask"
        >
          开始任务
        </button>
        <button
          class="btn"
          :disabled="serviceBusy"
          title="调用通用服务 /nav/charge，让机器人返回工作站"
          @click="doReturnStation"
        >
          返回工作站
        </button>
      </div>
    </div>

    <div class="common-section">
      <div class="common-title">手动 / 自动</div>
      <div class="tool-grid2">
        <button
          class="btn"
          :disabled="serviceBusy"
          title="调用通用服务 /device/manual，mode=0 切换手动模式"
          @click="doSetManualMode(0)"
        >
          切换手动
        </button>
        <button
          class="btn"
          :disabled="serviceBusy"
          title="调用通用服务 /device/manual，mode=1 切换自动模式"
          @click="doSetManualMode(1)"
        >
          切换自动
        </button>
      </div>
      <p v-if="modeError" class="tool-note warn-text">{{ modeError }}</p>
    </div>

    <div class="common-section">
      <div class="common-title">定位 / 目标点</div>
      <div class="tool-row">
        <button
          v-for="item in POSE_TOOLS"
          :key="item.tool"
          class="btn"
          :class="{ primary: isPoseActive(item.tool) }"
          :disabled="poseDisabled(item.tool)"
          :title="poseNote(item.tool)"
          @click="togglePose(item.tool)"
        >
          {{ isPoseActive(item.tool) ? `取消${item.label}` : item.label }}
        </button>
      </div>
      <div v-if="activePoseTool" class="tool-box">
        <span class="tool-meta">{{ activePoseNote }}</span>
        <span v-if="state.pendingPose" class="tool-mono">
          x {{ state.pendingPose.x.toFixed(2) }} · y {{ state.pendingPose.y.toFixed(2) }} · yaw
          {{ ((state.pendingPose.theta * 180) / Math.PI).toFixed(1) }}°
        </span>
        <span v-else class="tool-meta">等待在地图上点击选点…</span>
      </div>
      <span v-else-if="!state.slam.map_name" class="tool-meta warn-text">
        当前无地图名 map_name，重定位不可用
      </span>
    </div>

    <div class="common-section">
      <div class="common-title">地图管理</div>
      <div class="tool-meta">
        当前地图：{{ state.slam.map_name || '—' }} · 设备：{{ state.robotShadow?.device_id || '—' }}
      </div>
      <div class="tool-row">
        <select v-model="selectedMapUuid" class="tool-select tool-grow">
          <option value="">选择地图…</option>
          <option v-for="m in state.maps" :key="m.uuid" :value="m.uuid">
            {{ m.name }}{{ m.current ? '（当前）' : '' }} · {{ m.uuid }}
          </option>
        </select>
        <button
          class="btn tiny"
          :disabled="state.mapsLoading || state.status !== 'open'"
          @click="doRefreshMaps"
        >
          {{ state.mapsLoading ? '读取中…' : '刷新' }}
        </button>
      </div>
      <div v-if="selectedMap" class="tool-meta tool-mono">
        UUID：{{ selectedMap.uuid }} · origin：{{ selectedMap.origin_x.toFixed(2) }},
        {{ selectedMap.origin_y.toFixed(2) }}
      </div>
      <button
        class="btn small"
        :disabled="!selectedMap || state.servicePending || state.status !== 'open'"
        @click="doSwitchMap"
      >
        切换地图
      </button>
      <p v-if="state.mapsError" class="tool-note warn-text">{{ state.mapsError }}</p>
      <p class="tool-note">切图以当前定位位姿作为初始位姿，执行前会二次确认。</p>
    </div>

    <p class="tool-note">开始任务、返回工作站、重定位等执行前会二次确认；标注类在地图上点选并拖动朝向后确认下发。</p>
    <div v-if="state.lastService" class="tool-box service-result" :title="state.lastService">
      {{ state.lastService }}
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import {
  callService,
  cancelPoseTool,
  pushLog,
  refreshMaps,
  startPoseTool,
  state,
  switchMap,
} from '../../ros/app'
import type { PoseTool } from '../../ros/poseTool'

const POSE_TOOLS: { tool: PoseTool; label: string }[] = [
  { tool: 'relocate', label: '重定位' },
  { tool: 'initialpose', label: '初始位姿' },
  { tool: 'navgoal', label: '导航目标点' },
]

const POSE_NOTES: Record<PoseTool, string> = {
  relocate: '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才调用 /relocation 服务。',
  initialpose: '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才发布 /initialpose 话题。',
  navgoal: '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才下发导航目标点 /move_base_simple/goal。',
}

interface TaskMap {
  name?: string
}

interface CommonTask {
  id?: number | string
  name?: string
  mode?: string
  cycle?: number
  edgewise_flag?: number
  walk_speed_level?: string
  map?: TaskMap[]
}

const tasks = ref<CommonTask[]>([])
const selectedTaskId = ref('')
const tasksLoading = ref(false)
const tasksError = ref('')
const modeError = ref('')
const selectedTask = computed(
  () => tasks.value.find((t) => taskKey(t) === selectedTaskId.value) || null,
)

const serviceBusy = computed(() => state.servicePending || state.status !== 'open')

function taskKey(t: CommonTask): string {
  return String(t.id ?? '')
}

function taskMapName(t: CommonTask): string {
  const first = Array.isArray(t.map) ? t.map.find((m) => m && m.name) : undefined
  return first?.name || ''
}

function taskLabel(t: CommonTask): string {
  const map = taskMapName(t)
  return `${t.name || `任务 ${taskKey(t)}`}${map ? ` · ${map}` : ''}${t.mode ? ` · ${t.mode}` : ''}`
}

function parseCommonResponse(res: any): any {
  const raw = res && typeof res === 'object' && 'response' in res ? res.response : res
  if (typeof raw === 'string') {
    try {
      return JSON.parse(raw)
    } catch {
      return null
    }
  }
  return raw && typeof raw === 'object' ? raw : null
}

async function doRefreshTasks(): Promise<void> {
  if (tasksLoading.value || state.status !== 'open') return
  tasksLoading.value = true
  tasksError.value = ''
  try {
    const res = await callService('/task/list', { request: '' }, 15000)
    const body = parseCommonResponse(res)
    if (!body || body.success === false) {
      throw new Error(body?.message || '读取任务列表失败')
    }
    const data = Array.isArray(body.data) ? body.data : []
    tasks.value = data.filter((t: any) => t && t.id !== undefined && t.id !== null)
    if (
      selectedTaskId.value &&
      !tasks.value.some((t) => taskKey(t) === selectedTaskId.value)
    ) {
      selectedTaskId.value = ''
    }
  } catch (e) {
    tasksError.value = (e as Error).message
    pushLog('error', `读取任务列表失败：${tasksError.value}`)
  } finally {
    tasksLoading.value = false
  }
}
const activePoseTool = computed(() =>
  state.estimating && state.poseTool ? state.poseTool : null,
)
const activePoseNote = computed(() =>
  activePoseTool.value ? POSE_NOTES[activePoseTool.value] : '',
)

function isPoseActive(tool: PoseTool): boolean {
  return activePoseTool.value === tool
}

function poseDisabled(tool: PoseTool): boolean {
  return state.status !== 'open' || (tool === 'relocate' && !state.slam.map_name)
}

function poseNote(tool: PoseTool): string {
  return POSE_NOTES[tool]
}

function togglePose(tool: PoseTool): void {
  if (isPoseActive(tool)) cancelPoseTool()
  else startPoseTool(tool)
}

async function doStartTask(): Promise<void> {
  const task = selectedTask.value
  if (!task || serviceBusy.value) return
  const mapName = taskMapName(task)
  const payload = {
    cycle: task.cycle ?? 1,
    edgewise_flag: task.edgewise_flag ?? 0,
    mode: task.mode ?? '',
    name: task.name ?? '',
    walk_speed_level: task.walk_speed_level ?? 'high',
    map_name: mapName,
    type: 2,
    terminal: 1,
    task_id: task.id,
  }
  const text = `调用服务 /task/start 开始任务「${task.name || taskKey(task)}」？\n地图：${
    mapName || '无'
  }\n模式：${task.mode || '—'}`
  if (!window.confirm(text)) return
  try {
    const res = await callService('/task/start', { request: JSON.stringify(payload) }, 20000)
    const body = parseCommonResponse(res)
    if (body && body.success === false) {
      tasksError.value = body.message || '开始任务失败'
      pushLog('error', `开始任务失败：${tasksError.value}`)
    } else {
      tasksError.value = ''
      pushLog('info', `已请求开始任务：${task.name || taskKey(task)}`)
    }
  } catch {
    /* 已写入日志 */
  }
}

async function doReturnStation(): Promise<void> {
  if (serviceBusy.value) return
  if (!window.confirm('调用服务 /nav/charge 让机器人返回工作站？')) return
  try {
    await callService('/nav/charge', { request: '' })
  } catch {
    /* 已写入日志 */
  }
}

async function doSetManualMode(mode: 0 | 1): Promise<void> {
  if (serviceBusy.value) return
  const label = mode === 0 ? '手动' : '自动'
  if (!window.confirm(`调用服务 /device/manual 切换到${label}模式？`)) return
  try {
    const res = await callService('/device/manual', { request: JSON.stringify({ mode }) }, 10000)
    const body = parseCommonResponse(res)
    if (body && body.success === false) {
      modeError.value = body.message || `切换${label}模式失败`
      pushLog('error', modeError.value)
    } else {
      modeError.value = ''
      pushLog('info', `已请求切换${label}模式`)
    }
  } catch {
    /* 已写入日志 */
  }
}

const selectedMapUuid = ref('')
const selectedMap = computed(
  () => state.maps.find((m) => m.uuid === selectedMapUuid.value) || null,
)

async function doRefreshMaps(): Promise<void> {
  await refreshMaps()
  if (!selectedMapUuid.value) {
    const cur = state.maps.find((m) => m.current)
    if (cur) selectedMapUuid.value = cur.uuid
  }
}

async function doSwitchMap(): Promise<void> {
  const m = selectedMap.value
  if (!m) return
  const pose = state.slam.robot_pose
  const text = `切换地图到「${m.name}」(${m.uuid})？\n初始位姿 x=${pose.x.toFixed(2)} y=${pose.y.toFixed(2)} yaw=${(
    (pose.theta * 180) /
    Math.PI
  ).toFixed(1)}°`
  if (!window.confirm(text)) return
  try {
    await switchMap(m, pose.x, pose.y, pose.theta)
    pushLog('info', `已请求切换地图：${m.name}`)
    selectedMapUuid.value = m.uuid
    void refreshMaps()
  } catch {
    /* 已写入日志 */
  }
}

watch(
  () => state.status,
  (s) => {
    if (s === 'open') {
      void doRefreshMaps()
      void doRefreshTasks()
    }
  },
  { immediate: true },
)
</script>

<style scoped>
.common-body {
  gap: 8px;
}
.common-section {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding-bottom: 7px;
  border-bottom: 1px dashed #1b2a39;
}
.common-section:last-of-type {
  border-bottom: 0;
  padding-bottom: 0;
}
.common-title {
  color: #8ba3b8;
  font-size: 10px;
  font-weight: 600;
  letter-spacing: 0.02em;
}
.warn-text {
  color: #fcd34d;
}
.service-result {
  font-size: 10px;
  color: #9fb4c7;
  word-break: break-all;
  max-height: 54px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
</style>
