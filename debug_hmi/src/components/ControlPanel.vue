<template>
  <div class="control-panel">
    <div class="side-tabs">
      <button :class="{ active: tab === 'topics' }" @click="tab = 'topics'">话题</button>
      <button :class="{ active: tab === 'plugins' }" @click="tab = 'plugins'">插件</button>
      <button :class="{ active: tab === 'tools' }" @click="tab = 'tools'">工具</button>
    </div>

    <!-- 话题：只有订阅 + 渲染 -->
    <div v-show="tab === 'topics'" class="tab-body">
      <div class="row add-topic">
        <select v-model="newTopic" class="select">
          <option value="">选择话题…</option>
          <option v-for="t in state.topics" :key="t.name" :value="t.name">
            {{ t.name }} · {{ shortType(t.type) }}
          </option>
        </select>
        <button class="btn small" :disabled="!newTopic" @click="doAddDisplay">添加</button>
        <button class="btn tiny" :disabled="state.status !== 'open' || state.topicScanning" @click="doRefreshTopics">
          {{ state.topicScanning ? '…' : '刷新' }}
        </button>
      </div>
      <p v-if="state.displayError" class="error-text">{{ state.displayError }}</p>

      <div v-if="!state.displays.length" class="empty">暂无显示项</div>

      <div v-for="d in state.displays" :key="d.id" class="display-item">
        <div class="display-head">
          <label class="layer" :title="d.type">
            <input type="checkbox" :checked="d.enabled" @change="toggleDisplay(d.id)" />
            <span class="swatch" :style="{ background: d.color }" />
            <span class="layer-name">{{ d.topic }}</span>
          </label>
          <span class="type-tag">{{ shortType(d.type) }}</span>
          <button class="mini danger" title="移除" @click="removeDisplay(d.id)">×</button>
        </div>

        <div class="display-controls">
          <label v-if="d.type.includes('PointCloud')">
            数据源
            <select
              class="select mini-select"
              :value="d.source"
              @change="changeDisplaySource(d.id, ($event.target as HTMLSelectElement).value as any)"
            >
              <option value="topic">话题</option>
              <option value="pcd">本地 PCD / xzmap</option>
            </select>
          </label>
          <label>
            渲染
            <select
              class="select mini-select"
              :value="d.renderer"
              @change="updateDisplay(d.id, { renderer: ($event.target as HTMLSelectElement).value as any })"
            >
              <option v-for="r in rendererOptions(d)" :key="r" :value="r">{{ rendererLabel(r) }}</option>
            </select>
          </label>
          <label v-if="d.renderer === 'points' || d.renderer === 'laser'" class="point-size-row">
            点大小
            <input
              type="range"
              min="0.01"
              max="0.5"
              step="0.01"
              :value="d.pointSize"
              @input="setDisplayPointSize(d.id, ($event.target as HTMLInputElement).valueAsNumber)"
            />
            <span class="mono">{{ d.pointSize.toFixed(2) }}m</span>
          </label>
          <label v-if="d.renderer !== 'json'">
            颜色
            <input
              class="color-input"
              type="color"
              :value="d.color"
              @input="updateDisplay(d.id, { color: ($event.target as HTMLInputElement).value })"
            />
          </label>
          <label v-if="d.renderer === 'points' || d.renderer === 'laser'">
            着色
            <select
              class="select mini-select"
              :value="d.colorMode"
              @change="updateDisplay(d.id, { colorMode: ($event.target as HTMLSelectElement).value as any })"
            >
              <option v-if="d.renderer === 'points'" value="height">高度</option>
              <option value="intensity">强度/持久度</option>
              <option value="flat">固定</option>
            </select>
          </label>
          <label v-if="d.renderer === 'points'">
            体素
            <input
              class="input tiny-input"
              type="number"
              min="0"
              max="2"
              step="0.01"
              :value="numberFieldValue(d, 'voxel')"
              @input="onNumberFieldInput(d, 'voxel', $event)"
              @change="onNumberFieldChange(d, 'voxel', $event)"
            />
          </label>
          <label v-if="d.renderer === 'points'">
            上限
            <input
              class="input tiny-input"
              type="number"
              min="0"
              step="10000"
              :value="numberFieldValue(d, 'max')"
              @input="onNumberFieldInput(d, 'max', $event)"
              @change="onNumberFieldChange(d, 'max', $event)"
            />
          </label>
          <label
            v-if="d.renderer === 'points' && d.source === 'topic'"
            title="0=不限；>0 时只返回以机器人当前位置为圆心、该半径(m)内的点云（map 帧，先裁剪再体素化）"
          >
            范围m
            <input
              class="input tiny-input"
              type="number"
              min="0"
              max="500"
              step="1"
              :value="numberFieldValue(d, 'rangeRadius')"
              @input="onNumberFieldInput(d, 'rangeRadius', $event)"
              @change="onNumberFieldChange(d, 'rangeRadius', $event)"
            />
          </label>
          <label v-if="d.source === 'topic'">
            频率
            <select
              class="select mini-select"
              :value="d.rate"
              @change="updateDisplay(d.id, { rate: Number(($event.target as HTMLSelectElement).value) })"
            >
              <option :value="0">手动</option>
              <option :value="1">1Hz</option>
              <option :value="2">2Hz</option>
              <option :value="5">5Hz</option>
              <option :value="10">10Hz</option>
              <option :value="20">20Hz</option>
            </select>
          </label>
          <label
            v-if="d.source === 'topic'"
            class="cache-toggle"
            title="开启后前端保存最后一帧到本机 IndexedDB，桥端同时保留最后一条消息；重启 HMI 可直接恢复"
          >
            <input
              type="checkbox"
              :checked="d.cacheLast"
              @change="setDisplayCache(d.id, ($event.target as HTMLInputElement).checked)"
            />
            缓存
          </label>
          <button
            v-if="d.source === 'topic'"
            class="mini"
            :disabled="state.status !== 'open'"
            @click="grabTopic(d.id)"
          >
            抓取
          </button>
          <label v-if="d.source === 'pcd'" class="btn tiny file-btn pcd-file">
            {{ d.pcdName || '选择 PCD / xzmap 文件' }}
            <input type="file" accept=".pcd,.xzmap" @change="onDisplayPcd(d.id, $event)" />
          </label>
        </div>

        <div v-if="d.source === 'pcd'" class="display-stats">
          <span>本地地图</span>
          <span v-if="state.pcdCounts[d.id]">{{ state.pcdCounts[d.id].toLocaleString() }} 点</span>
          <span v-else>未选择文件</span>
        </div>
        <div v-else class="display-stats">
          <span v-if="d.rate === 0" class="manual-tag">手动</span>
          <span v-else>{{ d.stats.hz.toFixed(1) }} Hz</span>
          <span>{{ formatBytes(d.stats.bytes) }}/帧</span>
          <span>累计 {{ formatBytes(d.stats.total) }}</span>
          <span v-if="d.stats.age >= 0">{{ (d.stats.age / 1000).toFixed(1) }}s 前</span>
          <span v-if="d.renderer !== 'image' && state.pointCounts[d.topic]">
            {{ state.pointCounts[d.topic].toLocaleString() }} 点/格
          </span>
          <template v-if="d.renderer === 'points' && state.cloudMeta[d.topic]">
            <span
              class="actual-voxel"
              :title="`桥端实际参数：体素 ${formatVoxel(state.cloudMeta[d.topic]!.voxel)}，上限 ${state.cloudMeta[d.topic]!.maxPoints.toLocaleString()}，裁剪前 ${state.cloudMeta[d.topic]!.sourceCount.toLocaleString()} 点`"
            >
              实际体素 {{ formatVoxel(state.cloudMeta[d.topic]!.voxel) }}
            </span>
            <span v-if="state.cloudMeta[d.topic]!.rangeRadius > 0" class="range-active">
              范围 {{ formatRadius(state.cloudMeta[d.topic]!.rangeRadius) }}m
            </span>
            <span
              v-else-if="d.rangeRadius > 0"
              class="warn-text"
              title="机器人位姿不可用、话题不是 map 帧或桥端版本过旧，已回退全局点云"
            >
              范围未生效
            </span>
          </template>
          <span v-if="state.stats[d.topic]?.encodeMs">
            编码 {{ state.stats[d.topic].encodeMs!.toFixed(1) }}ms
          </span>
          <span v-if="state.stats[d.topic]?.dropped" class="warn-text">
            丢 {{ state.stats[d.topic].dropped }}
          </span>
        </div>
        <img
          v-if="d.renderer === 'image' && state.images[d.topic]"
          class="topic-thumb"
          :src="state.images[d.topic].url"
          :alt="d.topic"
          @click="openImage(d.topic)"
        />
      </div>

      <div v-if="gridInfo" class="foot">
        <span class="dim" :title="state.gridFromCache ? '来自本地缓存' : '本会话抓取'">
          {{ gridInfo }}
        </span>
      </div>
    </div>

    <!-- 插件：绑定话题的可视化卡片 -->
    <div v-show="tab === 'plugins'" class="tab-body">
      <p class="plugin-hint">插件也是话题订阅；点「订阅」开始，拖 ⠿ 到中间画布。</p>

      <PluginCard
        v-for="p in leftPlugins"
        :key="p.id"
        :plugin="p"
        mode="sidebar"
        class="plugin-block"
        @toggle="setPluginEnabled(p.id, $event)"
        @dock="dockPluginToCanvas(p.id, 24, 24)"
        @dragstart="onPluginDragStart($event, p)"
      />

      <div v-if="canvasPlugins.length" class="canvas-list">
        <span class="canvas-title">画布上</span>
        <div v-for="p in canvasPlugins" :key="p.id" class="canvas-row">
          <span>{{ p.title }}</span>
          <button class="mini" @click="undockPlugin(p.id)">收回</button>
        </div>
      </div>
    </div>

    <!-- 工具：控制类功能 -->
    <div v-show="tab === 'tools'" class="tab-body">
      <details class="sec" open>
        <summary>
          <span class="sec-title">设备控制</span>
          <span class="sec-meta">{{ motionText }}</span>
        </summary>
        <div class="sec-body">
          <div class="dpad">
            <button
              class="dpad-btn up"
              :class="{ active: activeDir === 'forward' }"
              :disabled="state.status !== 'open'"
              @pointerdown.prevent="startMotion('forward')"
              @pointerup="stopMotion"
              @pointerleave="stopMotion"
              @pointercancel="stopMotion"
              @contextmenu.prevent
            >
              ↑
            </button>
            <button
              class="dpad-btn left"
              :class="{ active: activeDir === 'left' }"
              :disabled="state.status !== 'open'"
              @pointerdown.prevent="startMotion('left')"
              @pointerup="stopMotion"
              @pointerleave="stopMotion"
              @pointercancel="stopMotion"
              @contextmenu.prevent
            >
              ←
            </button>
            <button class="dpad-btn stop" :disabled="state.status !== 'open'" @click="stopMotion">停</button>
            <button
              class="dpad-btn right"
              :class="{ active: activeDir === 'right' }"
              :disabled="state.status !== 'open'"
              @pointerdown.prevent="startMotion('right')"
              @pointerup="stopMotion"
              @pointerleave="stopMotion"
              @pointercancel="stopMotion"
              @contextmenu.prevent
            >
              →
            </button>
            <button
              class="dpad-btn down"
              :class="{ active: activeDir === 'back' }"
              :disabled="state.status !== 'open'"
              @pointerdown.prevent="startMotion('back')"
              @pointerup="stopMotion"
              @pointerleave="stopMotion"
              @pointercancel="stopMotion"
              @contextmenu.prevent
            >
              ↓
            </button>
          </div>

          <div class="speed-row">
            <label>
              线速度
              <input v-model.number="linearSpeed" type="range" min="0.05" max="0.5" step="0.05" />
              <span class="mono">{{ linearSpeed.toFixed(2) }} m/s</span>
            </label>
            <label>
              角速度
              <input v-model.number="angularSpeed" type="range" min="0.1" max="1.5" step="0.1" />
              <span class="mono">{{ angularSpeed.toFixed(1) }} rad/s</span>
            </label>
          </div>

          <p class="note">
            按住方向键持续运动，松开立即停；断线、切换页面或 0.5s 没收到新指令时服务端也会自动发零速。
            直接发布 <code>/cmd_vel</code>，使用前请先停止导航任务并确认周围安全。
          </p>
        </div>
      </details>

      <details class="sec">
        <summary>
          <span class="sec-title">初始位姿 / 导航点</span>
          <span class="sec-meta">{{ poseSummary }}</span>
        </summary>
        <div class="sec-body">
          <div class="row">
            <button
              class="btn"
              :class="{ primary: state.estimating }"
              :disabled="state.status !== 'open'"
              @click="toggleEstimate"
            >
              {{ state.estimating ? '取消点选' : '地图上点选' }}
            </button>
            <button class="btn" :disabled="!draftValid" @click="publishPose">发布 /initialpose</button>
            <button class="btn" :disabled="!draftValid || state.status !== 'open'" @click="sendNavGoal">
              下发导航点
            </button>
          </div>
          <div class="grid3">
            <label>x<input v-model.number="draft.x" class="input" type="number" step="0.1" /></label>
            <label>y<input v-model.number="draft.y" class="input" type="number" step="0.1" /></label>
            <label>yaw°<input v-model.number="draftTheta" class="input" type="number" step="1" /></label>
          </div>
          <div class="row">
            <button class="btn small" :disabled="!draftValid" @click="applyDraft">应用到标记</button>
            <button class="btn small" :disabled="!draftValid || state.servicePending" @click="doRelocate">
              调用 /relocation
            </button>
          </div>
          <p class="note">点选后拖鼠标调朝向，再选：<code>/initialpose</code> 走话题，<code>/relocation</code> 需要地图名；<strong>下发导航点</strong> = RViz 2D Nav Goal，车会按导航开过去（<code>/move_base_simple/goal</code>）。</p>
        </div>
      </details>

      <details class="sec">
        <summary>
          <span class="sec-title">控制</span>
          <span class="sec-meta">{{ busy ? '执行中…' : state.status === 'open' ? '就绪' : state.status }}</span>
        </summary>
        <div class="sec-body">
          <div class="grid2">
            <button class="btn" :disabled="busy" @click="doMode(1)">切到定位</button>
            <button class="btn" :disabled="busy" @click="doMode(0)">切到建图</button>
            <button class="btn warn" :disabled="busy" @click="doStopMap">结束建图</button>
            <button class="btn" :disabled="busy" @click="doDump">dump recorder</button>
          </div>
          <p class="note">建图模式会重建地图；结束建图会保存当前地图。都会二次确认。</p>
          <div v-if="state.lastService" class="service-result" :title="state.lastService">
            {{ state.lastService }}
          </div>
        </div>
      </details>

      <details class="sec">
        <summary>
          <span class="sec-title">服务调用台</span>
          <span class="sec-meta">{{ serviceBusy ? '调用中…' : serviceName }}</span>
        </summary>
        <div class="sec-body">
          <div class="row">
            <select v-model="serviceName" class="select mini-select grow" @change="onServiceChange">
              <option v-for="s in SERVICE_OPTIONS" :key="s.name" :value="s.name">{{ s.name }}</option>
            </select>
            <button
              class="btn small"
              :disabled="serviceBusy || state.status !== 'open'"
              @click="callGenericService"
            >
              {{ serviceBusy ? '调用中…' : '调用' }}
            </button>
          </div>
          <textarea
            v-model="serviceArgsText"
            class="input service-args"
            rows="5"
            spellcheck="false"
            placeholder='JSON 参数，例如 {"mode": 1}'
          ></textarea>
          <div class="row">
            <button class="btn small" @click="fillServiceTemplate">填充示例</button>
            <button class="btn small" :disabled="!serviceResult" @click="copyServiceResult">复制结果</button>
          </div>
          <pre v-if="serviceResult" class="diag-pre service-result-pre">{{ serviceResult }}</pre>
          <div v-if="serviceHistory.length" class="svc-history">
            <div class="svc-history-title">最近调用</div>
            <button
              v-for="h in serviceHistory"
              :key="h.id"
              class="svc-history-row"
              :class="h.ok ? 'ok' : 'bad'"
              :title="h.args"
              @click="loadServiceHistory(h)"
            >
              <span class="mono">{{ h.time }}</span>
              <span class="svc-name">{{ h.name }}</span>
              <span class="svc-state">{{ h.ok ? '成功' : '失败' }}</span>
            </button>
          </div>
          <p class="note">仅调用 bridge 白名单服务；执行前会显示 JSON 并二次确认。</p>
        </div>
      </details>

      <details class="sec">
        <summary>
          <span class="sec-title">设备 / 地图管理</span>
          <span class="sec-meta">{{ state.slam.map_name || '—' }}</span>
        </summary>
        <div class="sec-body">
          <div class="kv-line">
            <span>当前地图：{{ state.slam.map_name || '—' }}</span>
            <span>设备：{{ state.robotShadow?.device_id || '—' }}</span>
          </div>
          <div class="row">
            <select v-model="selectedMapUuid" class="select mini-select grow">
              <option value="">选择地图…</option>
              <option v-for="m in state.maps" :key="m.uuid" :value="m.uuid">
                {{ m.name }}{{ m.current ? '（当前）' : '' }} · {{ m.uuid }}
              </option>
            </select>
            <button
              class="btn small"
              :disabled="state.mapsLoading || state.status !== 'open'"
              @click="doRefreshMaps"
            >
              {{ state.mapsLoading ? '读取中…' : '刷新' }}
            </button>
          </div>
          <div v-if="selectedMap" class="kv-line">
            <span>UUID：{{ selectedMap.uuid }}</span>
            <span>origin：{{ selectedMap.origin_x.toFixed(2) }}, {{ selectedMap.origin_y.toFixed(2) }}</span>
          </div>
          <button
            class="btn small"
            :disabled="!selectedMap || state.servicePending || state.status !== 'open'"
            @click="doSwitchMap"
          >
            切换地图
          </button>
          <p v-if="state.mapsError" class="note warn-text">{{ state.mapsError }}</p>
          <p class="note">切图以当前定位位姿作为初始位姿，执行前会二次确认。</p>
        </div>
      </details>

      <details class="sec">
        <summary>
          <span class="sec-title">缓存 / 诊断</span>
          <span class="sec-meta">{{ cacheMeta }}</span>
        </summary>
        <div class="sec-body">
          <p class="note">{{ cacheText }}</p>
          <div class="row">
            <button class="btn small" @click="refreshCacheInfo">刷新占用</button>
            <button class="btn small" @click="doClearGridCache">清栅格缓存</button>
            <button class="btn small" @click="doClearMapCache">清本地地图缓存</button>
            <button class="btn small" @click="doClearFrameCache">清显示项缓存</button>
          </div>
        </div>
      </details>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import {
  addDisplay,
  bridge,
  callService,
  changeDisplaySource,
  dockPluginToCanvas,
  dumpRecorder,
  grabTopic,
  loadPcdIntoDisplay,
  openImagePreview,
  publishInitialPose,
  publishNavGoal,
  pushLog,
  refreshMaps,
  refreshTopics,
  relocate,
  removeDisplay,
  setDisplayCache,
  setDisplayPointSize,
  setPendingPose,
  setPluginEnabled,
  state,
  stopMapOperation,
  switchMap,
  switchSlamMode,
  toggleDisplay,
  undockPlugin,
  updateDisplay,
  type DisplayItem,
  type PluginItem,
  type RendererKind,
} from '../ros/app'
import { clearAllDisplayMapCache } from '../ros/mapCache'
import { clearGridCache } from '../ros/gridCache'
import { clearAllDisplayFrameCache } from '../ros/topicCache'
import PluginCard from './plugins/PluginCard.vue'

const tab = ref<'topics' | 'plugins' | 'tools'>('topics')
const newTopic = ref('')

const leftPlugins = computed(() => state.plugins.filter((p) => p.dock === 'left'))
const canvasPlugins = computed(() => state.plugins.filter((p) => p.dock === 'canvas'))

function onPluginDragStart(e: DragEvent, p: PluginItem): void {
  e.dataTransfer?.setData('text/plain', p.id)
  if (e.dataTransfer) e.dataTransfer.effectAllowed = 'move'
}

function doAddDisplay(): void {
  if (!newTopic.value) return
  addDisplay(newTopic.value)
  newTopic.value = ''
}

// 编辑中的数字输入保留原始字符串，避免 500ms 状态刷新触发重渲染时把输入值改回旧值
const editingNumbers = reactive<Record<string, string>>({})

type NumberField = 'voxel' | 'max' | 'rangeRadius'

function numberFieldKey(id: string, field: NumberField): string {
  return `${id}:${field}`
}

function numberFieldValue(d: DisplayItem, field: NumberField): string | number {
  const key = numberFieldKey(d.id, field)
  return key in editingNumbers ? editingNumbers[key] : d[field]
}

function onNumberFieldInput(d: DisplayItem, field: NumberField, event: Event): void {
  const raw = (event.target as HTMLInputElement).value
  editingNumbers[numberFieldKey(d.id, field)] = raw
  if (raw === '') return
  const n = Number(raw)
  if (!Number.isFinite(n)) return
  if (field === 'voxel') updateDisplay(d.id, { voxel: Math.max(0, Math.min(2, n)) })
  else if (field === 'rangeRadius') updateDisplay(d.id, { rangeRadius: Math.max(0, Math.min(500, n)) })
  else updateDisplay(d.id, { max: Math.max(0, Math.round(n)) })
}

function onNumberFieldChange(d: DisplayItem, field: NumberField, event: Event): void {
  onNumberFieldInput(d, field, event)
  delete editingNumbers[numberFieldKey(d.id, field)]
}

async function onDisplayPcd(id: string, event: Event): Promise<void> {
  const input = event.target as HTMLInputElement
  const file = input.files?.[0]
  if (!file) return
  try {
    await loadPcdIntoDisplay(id, file)
  } finally {
    input.value = ''
  }
}

function doRefreshTopics(): void {
  void refreshTopics()
}

function openImage(topic: string): void {
  openImagePreview(topic)
}

// -------------------------------------------------------------- device control

type MoveDir = '' | 'forward' | 'back' | 'left' | 'right'

const activeDir = ref<MoveDir>('')
const linearSpeed = ref(0.15)
const angularSpeed = ref(0.6)
let motionTimer: number | null = null

const motionText = computed(() => {
  if (!activeDir.value) return '按住运动'
  const label = { forward: '前进', back: '后退', left: '左转', right: '右转' }[activeDir.value]
  return `${label}中…`
})

function publishMotion(): void {
  const dir = activeDir.value
  if (!dir) return
  let linear = 0
  let angular = 0
  if (dir === 'forward') linear = linearSpeed.value
  else if (dir === 'back') linear = -linearSpeed.value
  else if (dir === 'left') angular = angularSpeed.value
  else if (dir === 'right') angular = -angularSpeed.value
  bridge.setTwist(linear, angular)
}

function startMotion(dir: Exclude<MoveDir, ''>): void {
  if (state.status !== 'open') return
  if (motionTimer !== null) {
    window.clearInterval(motionTimer)
    motionTimer = null
  }
  activeDir.value = dir
  publishMotion()
  motionTimer = window.setInterval(publishMotion, 100)
}

function stopMotion(): void {
  if (motionTimer !== null) {
    window.clearInterval(motionTimer)
    motionTimer = null
  }
  if (state.status === 'open') bridge.setTwist(0, 0)
  activeDir.value = ''
}

function onGlobalStop(): void {
  if (activeDir.value) stopMotion()
}

function onVisibilityChange(): void {
  if (document.hidden) onGlobalStop()
}

function shortType(type: string): string {
  return type ? type.split('/').pop() || type : '?'
}

function rendererLabel(r: RendererKind): string {
  const labels: Record<RendererKind, string> = {
    points: '点云',
    grid: '栅格',
    laser: '激光',
    path: '路径',
    polygon: '多边形',
    image: '图像',
    status: '状态',
    json: 'JSON',
  }
  return labels[r] ?? r
}

function rendererOptions(d: DisplayItem): RendererKind[] {
  const base: RendererKind[] = ['json']
  if (d.type.includes('PointCloud')) return ['points', 'image', 'json']
  if (d.type.includes('OccupancyGrid')) return ['grid', 'image', 'json']
  if (d.type.includes('LaserScan')) return ['laser', 'image', 'json']
  if (d.type.endsWith('/Path')) return ['path', 'image', 'json']
  if (d.type.includes('Polygon')) return ['polygon', 'image', 'json']
  if (d.type.includes('Image')) return ['image', 'json']
  if (d.type.includes('SlamInfo')) return ['status', 'json']
  // 类型未知时允许手动选择，方便接入自定义消息
  return ['points', 'grid', 'laser', 'path', 'polygon', 'image', ...base, 'status']
}

function formatBytes(n: number): string {
  if (!n) return '0 B'
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(2)} MB`
  if (n >= 1024) return `${(n / 1024).toFixed(2)} KB`
  return `${n} B`
}

function formatVoxel(v: number): string {
  return v > 0 ? `${v.toFixed(2)}m` : '无压缩'
}

function formatRadius(v: number): string {
  return Number.isInteger(v) ? String(v) : v.toFixed(1)
}

const busy = computed(() => state.servicePending || state.status !== 'open')

const gridInfo = computed(() => {
  if (!state.gridTime) return ''
  return `${(state.gridCells / 1e6).toFixed(1)}M 格 · ${ageText(Date.now() - state.gridTime)}前`
})

// -------------------------------------------------------------- service console

interface ServiceHistoryItem {
  id: number
  time: string
  name: string
  args: string
  ok: boolean
  result: string
}

const SERVICE_OPTIONS = [
  { name: '/slam/mode_switch', template: '{\n  "mode": 1\n}' },
  { name: '/slam/dump_recorder', template: '{}' },
  { name: '/stop_map_operation', template: '{}' },
  { name: '/switch_map', template: '{}' },
  { name: '/localization/switch_map', template: '{}' },
  { name: '/relocation', template: '{}' },
  { name: '/localization/relocalize', template: '{}' },
  { name: '/localization/set_initial_pose', template: '{}' },
  { name: '/update_map_operation', template: '{}' },
]

const serviceName = ref(SERVICE_OPTIONS[0].name)
const serviceArgsText = ref(SERVICE_OPTIONS[0].template)
const serviceResult = ref('')
const serviceBusy = ref(false)
const serviceHistory = ref<ServiceHistoryItem[]>([])
let serviceHistorySeq = 1

function templateForService(name: string): string {
  if (name === '/stop_map_operation' || name === '/switch_map' || name === '/localization/switch_map' || name === '/relocation') {
    return JSON.stringify({ map_name: state.slam.map_name || '' }, null, 2)
  }
  return SERVICE_OPTIONS.find((s) => s.name === name)?.template ?? '{}'
}

function fillServiceTemplate(): void {
  serviceArgsText.value = templateForService(serviceName.value)
}

function onServiceChange(): void {
  serviceResult.value = ''
  fillServiceTemplate()
}

function pushServiceHistory(ok: boolean, result: string): void {
  const d = new Date()
  const pad = (n: number) => String(n).padStart(2, '0')
  serviceHistory.value.unshift({
    id: serviceHistorySeq++,
    time: `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`,
    name: serviceName.value,
    args: serviceArgsText.value,
    ok,
    result,
  })
  if (serviceHistory.value.length > 8) serviceHistory.value.length = 8
}

async function callGenericService(): Promise<void> {
  if (serviceBusy.value || state.status !== 'open') return
  let args: Record<string, unknown>
  try {
    const parsed = JSON.parse(serviceArgsText.value.trim() || '{}')
    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
      throw new Error('参数必须是 JSON 对象')
    }
    args = parsed as Record<string, unknown>
  } catch (e) {
    serviceResult.value = `JSON 解析失败：${(e as Error).message}`
    return
  }
  const preview = JSON.stringify(args, null, 2)
  if (!window.confirm(`调用服务 ${serviceName.value}？\n${preview}`)) return
  serviceBusy.value = true
  try {
    const res = await callService(serviceName.value, args, 20000)
    const text = JSON.stringify(res, null, 2)
    serviceResult.value = text
    pushServiceHistory(true, text)
  } catch (e) {
    const text = (e as Error).message
    serviceResult.value = text
    pushServiceHistory(false, text)
  } finally {
    serviceBusy.value = false
  }
}

function loadServiceHistory(h: ServiceHistoryItem): void {
  serviceName.value = h.name
  serviceArgsText.value = h.args
  serviceResult.value = h.result
}

async function copyServiceResult(): Promise<void> {
  try {
    await navigator.clipboard.writeText(serviceResult.value)
    pushLog('info', '已复制服务调用结果')
  } catch (e) {
    pushLog('warn', `复制失败：${(e as Error).message}`)
  }
}

function onControlTabEvent(e: Event): void {
  const tabName = (e as CustomEvent<string>).detail
  if (tabName === 'topics' || tabName === 'plugins' || tabName === 'tools') {
    tab.value = tabName
  }
}

const selectedMapUuid = ref('')
const selectedMap = computed(() => state.maps.find((m) => m.uuid === selectedMapUuid.value) || null)
const cacheMeta = ref('')
const cacheText = ref(
  '显示项缓存默认关闭；开启“缓存”后前端在本机 IndexedDB 保存最后一帧，桥端也保留最后一条消息，重启 HMI 可直接恢复。',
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
  const text = `切换地图到「${m.name}」(${m.uuid})？\n初始位姿 x=${pose.x.toFixed(2)} y=${pose.y.toFixed(2)} yaw=${((pose.theta * 180) / Math.PI).toFixed(1)}°`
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

async function refreshCacheInfo(): Promise<void> {
  const parts: string[] = []
  try {
    if (navigator.storage?.estimate) {
      const est = await navigator.storage.estimate()
      const used = est.usage ?? 0
      const quota = est.quota ?? 0
      parts.push(`站点存储 ${(used / 1024 / 1024).toFixed(1)} MB / ${(quota / 1024 / 1024).toFixed(0)} MB`)
    }
  } catch {
    /* ignore */
  }
  try {
    parts.push(`localStorage ${(JSON.stringify(localStorage).length / 1024).toFixed(1)} KB`)
  } catch {
    /* ignore */
  }
  cacheText.value = parts.join(' · ') || '无法读取缓存占用'
  cacheMeta.value = parts[0] || '诊断'
}

async function doClearGridCache(): Promise<void> {
  try {
    await clearGridCache()
    pushLog('info', '已清理栅格缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理栅格缓存失败：${(e as Error).message}`)
  }
}

async function doClearFrameCache(): Promise<void> {
  if (!window.confirm('清理前端显示项缓存（IndexedDB 中保存的最后一帧点云/栅格）？')) return
  try {
    await clearAllDisplayFrameCache()
    pushLog('info', '已清理前端显示项缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理显示项缓存失败：${(e as Error).message}`)
  }
}

async function doClearMapCache(): Promise<void> {
  if (!window.confirm('清理所有本地 PCD/xzmap 的 IndexedDB 缓存？')) return
  try {
    await clearAllDisplayMapCache()
    pushLog('info', '已清理本地地图缓存')
    await refreshCacheInfo()
  } catch (e) {
    pushLog('warn', `清理地图缓存失败：${(e as Error).message}`)
  }
}

const poseSummary = computed(() => {
  const pose = state.pendingPose
  if (!pose) return state.estimating ? '点选中' : '未选点'
  return `x ${pose.x.toFixed(2)} · y ${pose.y.toFixed(2)} · ${((pose.theta * 180) / Math.PI).toFixed(0)}°`
})

const draft = reactive({ x: 0, y: 0 })
const draftTheta = ref(0)

const draftValid = computed(
  () => Number.isFinite(draft.x) && Number.isFinite(draft.y) && Number.isFinite(draftTheta.value),
)

watch(
  () => state.pendingPose,
  (pose) => {
    if (!pose) return
    draft.x = Math.round(pose.x * 100) / 100
    draft.y = Math.round(pose.y * 100) / 100
    draftTheta.value = Math.round((pose.theta * 180) / Math.PI)
  },
  { deep: true },
)

function ageText(age: number): string {
  if (age < 0) return '—'
  if (age < 1000) return `${age}ms`
  return `${(age / 1000).toFixed(1)}s`
}

function toggleEstimate(): void {
  if (state.estimating) {
    setPendingPose(null)
  } else {
    state.estimating = true
    pushLog('info', '在地图上点击放置初始位姿（Esc 取消）')
  }
}

function applyDraft(): void {
  if (!draftValid.value) return
  setPendingPose({ x: draft.x, y: draft.y, theta: (draftTheta.value * Math.PI) / 180 })
}

function publishPose(): void {
  if (!draftValid.value) return
  publishInitialPose(draft.x, draft.y, (draftTheta.value * Math.PI) / 180)
  setPendingPose(null)
}

function sendNavGoal(): void {
  if (!draftValid.value) return
  publishNavGoal(draft.x, draft.y, (draftTheta.value * Math.PI) / 180)
  setPendingPose(null)
}

async function doRelocate(): Promise<void> {
  if (!draftValid.value) return
  const name = state.slam.map_name
  if (!name) {
    pushLog('warn', '没有地图名（/slam/info 未给出 map_name），无法调用 /relocation')
    return
  }
  if (!window.confirm(`调用 /relocation：地图 ${name}\nx=${draft.x} y=${draft.y} yaw=${draftTheta.value}°`)) return
  try {
    await relocate(name, draft.x, draft.y, (draftTheta.value * Math.PI) / 180)
    setPendingPose(null)
  } catch {
    /* 已写入日志 */
  }
}

async function doMode(mode: 0 | 1): Promise<void> {
  const text = mode === 1 ? '切换到定位模式？' : '切换到建图模式？（会开始新的建图）'
  if (!window.confirm(text)) return
  try {
    await switchSlamMode(mode)
  } catch {
    /* 已写入日志 */
  }
}

async function doStopMap(): Promise<void> {
  const name = state.slam.map_name || 'map'
  if (!window.confirm(`结束建图并保存为「${name}」？`)) return
  try {
    await stopMapOperation(name)
  } catch {
    /* 已写入日志 */
  }
}

async function doDump(): Promise<void> {
  try {
    await dumpRecorder()
  } catch {
    /* 已写入日志 */
  }
}

onMounted(() => {
  window.addEventListener('pointerup', onGlobalStop)
  window.addEventListener('pointercancel', onGlobalStop)
  window.addEventListener('blur', onGlobalStop)
  window.addEventListener('hmi:control-tab', onControlTabEvent)
  document.addEventListener('visibilitychange', onVisibilityChange)
  void refreshCacheInfo()
})

watch(
  () => state.status,
  (s) => {
    if (s === 'open') void doRefreshMaps()
  },
  { immediate: true },
)
onBeforeUnmount(() => {
  stopMotion()
  window.removeEventListener('pointerup', onGlobalStop)
  window.removeEventListener('pointercancel', onGlobalStop)
  window.removeEventListener('blur', onGlobalStop)
  window.removeEventListener('hmi:control-tab', onControlTabEvent)
  document.removeEventListener('visibilitychange', onVisibilityChange)
})
</script>


<style scoped>
.control-panel {
  display: flex;
  flex-direction: column;
  padding: 2px 0 12px;
}

.sec {
  border-bottom: 1px solid var(--line);
}
.sec > summary {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 9px 12px;
  cursor: pointer;
  user-select: none;
  list-style: none;
  color: var(--dim);
}
.sec > summary::-webkit-details-marker {
  display: none;
}
.sec > summary::before {
  content: '▸';
  font-size: 9px;
  color: #4f6375;
  transition: transform 0.12s ease;
}
.sec[open] > summary::before {
  transform: rotate(90deg);
}
.sec > summary:hover {
  background: rgba(56, 189, 248, 0.04);
}
.sec-title {
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.06em;
  color: #a9bccd;
}
.sec-meta {
  margin-left: auto;
  font-size: 10px;
  color: var(--dim);
  font-variant-numeric: tabular-nums;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  max-width: 55%;
}
.sec-body {
  padding: 0 12px 11px;
}

.prompt {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 7px 8px;
  border: 1px dashed #2a3d4f;
  border-radius: 5px;
  background: #0b141d;
  font-size: 10.5px;
  color: #7e91a4;
}
.prompt code {
  color: #7dd3fc;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.prompt .mini {
  margin-left: auto;
}

.source-hint {
  margin: 0 0 8px;
  color: var(--dim);
  font-size: 11px;
  line-height: 1.5;
}

.add-topic {
  display: flex;
  gap: 6px;
  align-items: center;
}

.select {
  flex: 1;
  min-width: 0;
  background: #0b141d;
  border: 1px solid var(--line);
  color: var(--text);
  border-radius: 4px;
  padding: 4px 6px;
  font-size: 11px;
}

.mini-select {
  flex: none;
  width: 74px;
  padding: 2px 4px;
}

.tiny-input {
  width: 62px;
  padding: 2px 4px;
}

.color-input {
  width: 28px;
  height: 22px;
  padding: 0;
  border: 1px solid var(--line);
  background: transparent;
  border-radius: 4px;
}

.display-item {
  border: 1px solid var(--line);
  border-radius: 6px;
  padding: 6px 8px;
  margin-bottom: 7px;
  background: rgba(11, 20, 29, 0.55);
}

.display-head {
  display: flex;
  align-items: center;
  gap: 6px;
}

.display-head .layer {
  flex: 1;
  min-width: 0;
}

.type-tag {
  color: var(--dim);
  font-size: 10px;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  white-space: nowrap;
}

.display-controls {
  display: flex;
  flex-wrap: wrap;
  gap: 6px 10px;
  margin-top: 6px;
  align-items: center;
  color: var(--dim);
  font-size: 10.5px;
}

.display-controls label {
  display: flex;
  align-items: center;
  gap: 4px;
}

.cache-toggle {
  color: #9fb4c7;
  cursor: pointer;
}

.warn-text {
  color: #fbbf24;
}

.kv-line {
  display: flex;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  margin: 4px 0 6px;
  font-size: 10px;
  color: #8fa7bb;
}

.point-size-row input[type='range'] {
  width: 88px;
}

.point-size-row .mono {
  width: 42px;
  color: #b9cedf;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 10px;
}

.pcd-file {
  max-width: 150px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.display-stats {
  display: flex;
  flex-wrap: wrap;
  gap: 10px;
  margin-top: 5px;
  color: #7f97ab;
  font-size: 10px;
  font-variant-numeric: tabular-nums;
}

.manual-tag {
  color: #fbbf24;
}

.actual-voxel {
  color: #7dd3fc;
}

.range-active {
  color: #34d399;
}

.topic-thumb {
  display: block;
  width: 100%;
  max-height: 160px;
  object-fit: contain;
  margin-top: 6px;
  border: 1px solid var(--line);
  border-radius: 4px;
  background: #05090d;
  cursor: zoom-in;
}

.traffic-total {
  display: flex;
  gap: 16px;
  margin-top: 8px;
  padding-top: 6px;
  border-top: 1px dashed var(--line);
  color: #7f97ab;
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
}

.traffic-total b {
  color: #a9bccd;
  font-weight: 600;
}

.tank-grid {
  display: grid;
  gap: 6px;
  margin: 6px 0 8px;
}

.tank-head {
  display: flex;
  justify-content: space-between;
  color: var(--dim);
  font-size: 10px;
  margin-bottom: 3px;
}

.tank-head b {
  color: #b9cedf;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}

.tank-bar {
  height: 6px;
  border-radius: 3px;
  background: #10202c;
  overflow: hidden;
}

.tank-bar i {
  display: block;
  height: 100%;
  border-radius: 3px;
  background: #38bdf8;
  transition: width 0.25s linear;
}

.tank-bar i.ok {
  background: #34d399;
}
.tank-bar i.warn {
  background: #fbbf24;
}
.tank-bar i.bad {
  background: #f87171;
}
.tank-bar i.water {
  background: #38bdf8;
}
.tank-bar i.dirty {
  background: #a78bfa;
}

.fault-box {
  margin-top: 8px;
  padding: 6px 8px;
  border: 1px solid rgba(248, 113, 113, 0.3);
  border-radius: 5px;
  background: rgba(80, 20, 20, 0.18);
}

.fault-head {
  color: #fca5a5;
  font-size: 10.5px;
  font-weight: 600;
  margin-bottom: 4px;
}

.fault-item {
  display: flex;
  gap: 6px;
  align-items: baseline;
  font-size: 10px;
  color: #d6b3b3;
  line-height: 1.5;
}

.fault-level {
  flex: none;
  color: #fca5a5;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.fault-text {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.dpad {
  display: grid;
  grid-template-columns: repeat(3, 46px);
  grid-template-rows: repeat(3, 38px);
  gap: 4px;
  justify-content: center;
  margin: 4px auto 10px;
  touch-action: none;
  user-select: none;
}

.dpad-btn {
  border: 1px solid var(--line);
  border-radius: 5px;
  background: #0b141d;
  color: #b9cedf;
  font-size: 17px;
  line-height: 1;
  cursor: pointer;
  touch-action: none;
}

.dpad-btn:hover:not(:disabled) {
  border-color: #3b6d8d;
  color: #e2f3ff;
}

.dpad-btn.active {
  background: #1d4f6a;
  border-color: #38bdf8;
  color: #e0f2fe;
}

.dpad-btn:disabled {
  opacity: 0.35;
  cursor: not-allowed;
}

.dpad-btn.up {
  grid-column: 2;
  grid-row: 1;
}
.dpad-btn.left {
  grid-column: 1;
  grid-row: 2;
}
.dpad-btn.stop {
  grid-column: 2;
  grid-row: 2;
  color: #fca5a5;
  border-color: #5b2b2b;
}
.dpad-btn.right {
  grid-column: 3;
  grid-row: 2;
}
.dpad-btn.down {
  grid-column: 2;
  grid-row: 3;
}

.speed-row {
  display: flex;
  flex-direction: column;
  gap: 5px;
  margin-bottom: 6px;
}

.speed-row label {
  display: grid;
  grid-template-columns: 46px 1fr 68px;
  align-items: center;
  gap: 6px;
  color: var(--dim);
  font-size: 10.5px;
}

.speed-row input[type='range'] {
  width: 100%;
}

.mini.danger {
  color: #fca5a5;
}

.service-args {
  width: 100%;
  margin-top: 6px;
  resize: vertical;
  min-height: 86px;
  font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  font-size: 10px;
  line-height: 1.45;
}
.service-result-pre {
  max-height: 150px;
  white-space: pre-wrap;
  word-break: break-all;
}
.svc-history {
  margin-top: 7px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.svc-history-title {
  color: var(--dim);
  font-size: 9px;
  margin-bottom: 1px;
}
.svc-history-row {
  display: grid;
  grid-template-columns: 54px minmax(0, 1fr) auto;
  gap: 5px;
  align-items: center;
  width: 100%;
  padding: 2px 4px;
  border: 1px solid transparent;
  border-radius: 3px;
  background: #0b141d;
  color: #8fa7bb;
  font-size: 9.5px;
  text-align: left;
  cursor: pointer;
}
.svc-history-row:hover {
  border-color: #2b4054;
}
.svc-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.svc-state {
  font-size: 9px;
}
.svc-history-row.ok .svc-state {
  color: #6ee7b7;
}
.svc-history-row.bad .svc-state {
  color: #fca5a5;
}

.diag-pre {
  max-height: 180px;
  overflow: auto;
  margin: 6px 0 0;
  padding: 6px 8px;
  background: #080f16;
  border: 1px solid var(--line);
  border-radius: 4px;
  color: #9fb4c7;
  font-size: 10.5px;
  line-height: 1.45;
}

.map-file {
  margin-top: 8px;
}
.file-btn {
  position: relative;
  overflow: hidden;
  cursor: pointer;
}
.file-btn.disabled {
  opacity: 0.5;
  pointer-events: none;
}
.file-btn input {
  position: absolute;
  inset: 0;
  opacity: 0;
  cursor: pointer;
}
.error-text {
  margin: 6px 0 0;
  font-size: 10px;
  line-height: 1.5;
  color: var(--bad);
  word-break: break-all;
}

.badges {
  display: flex;
  gap: 5px;
  flex-wrap: wrap;
}
.badge {
  font-size: 10.5px;
  padding: 2px 7px;
  border-radius: 4px;
  border: 1px solid var(--line);
  color: var(--text);
  background: #0e1620;
}
.badge.ok {
  color: #6ee7b7;
  border-color: rgba(52, 211, 153, 0.45);
  background: rgba(52, 211, 153, 0.1);
}
.badge.warn {
  color: #fcd34d;
  border-color: rgba(251, 191, 36, 0.45);
  background: rgba(251, 191, 36, 0.1);
}
.badge.bad {
  color: #fca5a5;
  border-color: rgba(248, 113, 113, 0.5);
  background: rgba(248, 113, 113, 0.12);
}
.badge.ghost {
  color: var(--dim);
}

.meter {
  position: relative;
  height: 5px;
  margin: 9px 0 6px;
  border-radius: 3px;
  background: #0c141d;
  overflow: hidden;
  border: 1px solid #17222e;
}
.meter-fill {
  height: 100%;
  background: var(--accent);
  transition: width 0.2s linear;
}
.meter-fill.ok {
  background: var(--ok);
}
.meter-fill.warn {
  background: var(--warn);
}
.meter-fill.bad {
  background: var(--bad);
}
.meter-mark {
  position: absolute;
  left: 80%;
  top: -1px;
  width: 1px;
  height: 7px;
  background: rgba(255, 255, 255, 0.45);
}

.spark-wrap {
  position: relative;
  margin: 0 0 7px;
}
.spark {
  display: block;
  width: 100%;
  height: 60px;
}
.spark polyline {
  fill: none;
  stroke: var(--accent);
  stroke-width: 1.3;
  vector-effect: non-scaling-stroke;
}
.spark-threshold {
  stroke: rgba(251, 191, 36, 0.45);
  stroke-width: 1;
  stroke-dasharray: 3 3;
}
.spark-label {
  position: absolute;
  right: 1px;
  top: -4px;
  font-size: 9px;
  color: #54687a;
}
.spark-empty {
  margin: 0 0 7px;
  padding: 6px 0;
  border-top: 1px dashed var(--line);
  border-bottom: 1px dashed var(--line);
  color: #54687a;
  font-size: 10px;
  text-align: center;
}

.lost-box {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
  margin: 0 0 8px;
  padding: 5px 7px;
  border: 1px solid rgba(248, 113, 113, 0.3);
  border-radius: 5px;
  background: rgba(80, 20, 20, 0.18);
  color: #d6b3b3;
  font-size: 10px;
  line-height: 1.5;
}

.lost-box .mono {
  color: #fca5a5;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.kv2 {
  display: grid;
  grid-template-columns: auto minmax(0, 1fr) auto minmax(0, 1fr);
  gap: 3px 8px;
  margin: 2px 0 0;
  font-size: 10.5px;
  align-items: baseline;
}
.kv2 dt {
  color: var(--dim);
  white-space: nowrap;
}
.kv2 dd {
  margin: 0;
  color: var(--text);
  font-variant-numeric: tabular-nums;
  text-align: left;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.kv2 dt:nth-of-type(2n) {
  padding-left: 4px;
  border-left: 1px solid rgba(30, 42, 56, 0.6);
}

.pose {
  display: flex;
  flex-direction: column;
  gap: 2px;
  margin-top: 7px;
  padding: 5px 7px;
  border: 1px solid #17222e;
  border-radius: 5px;
  background: #0b141d;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 10.5px;
}
.pose > div {
  display: flex;
  align-items: baseline;
  gap: 7px;
}
.pose .k {
  flex: none;
  width: 20px;
  color: #54687a;
}
.pose .v {
  color: #c7d8e6;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.01em;
}
.pose .u {
  margin-left: auto;
  font-size: 9px;
  color: #4a5d6f;
}

.sub {
  margin-top: 7px;
  border-top: 1px solid rgba(30, 42, 56, 0.55);
  padding-top: 6px;
}
.sub > summary {
  cursor: pointer;
  font-size: 10px;
  color: var(--dim);
  list-style: none;
}
.sub > summary::-webkit-details-marker {
  display: none;
}
.sub > summary::before {
  content: '+ ';
  color: #4f6375;
}
.sub[open] > summary::before {
  content: '− ';
}
.sub pre {
  margin: 6px 0 0;
  max-height: 130px;
  overflow: auto;
  font-size: 9.5px;
  line-height: 1.5;
  color: #9fb4c7;
  white-space: pre-wrap;
  word-break: break-all;
}

.layer-grid {
  display: flex;
  flex-direction: column;
  gap: 1px;
}
.layer-item {
  display: flex;
  align-items: center;
  gap: 6px;
  min-height: 25px;
}
.layer {
  display: flex;
  align-items: center;
  gap: 7px;
  flex: 1;
  min-width: 0;
  font-size: 11.5px;
  cursor: pointer;
  color: #b9c9d8;
}
.layer input {
  accent-color: var(--accent);
  margin: 0;
}
.swatch {
  width: 7px;
  height: 7px;
  border-radius: 2px;
  flex: none;
  opacity: 0.9;
}
.layer-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.layer-count {
  margin-left: 2px;
  font-size: 9.5px;
  color: #6b8ba6;
  font-variant-numeric: tabular-nums;
}
.mini {
  flex: none;
  padding: 1px 6px;
  border: 1px solid #223243;
  border-radius: 4px;
  background: #0b141d;
  color: #7e91a4;
  font-size: 9.5px;
  cursor: pointer;
  font-variant-numeric: tabular-nums;
}
.mini:hover:not(:disabled) {
  border-color: #3a536a;
  color: #cfe4f5;
}
.mini:disabled {
  opacity: 0.35;
  cursor: not-allowed;
}
.mini.warn {
  border-color: rgba(251, 191, 36, 0.5);
  color: #fcd34d;
}

.foot {
  display: flex;
  align-items: center;
  gap: 10px;
  margin-top: 7px;
  padding-top: 7px;
  border-top: 1px solid rgba(30, 42, 56, 0.55);
}
.slider-row {
  display: flex;
  align-items: center;
  gap: 7px;
  flex: 1;
  min-width: 0;
  font-size: 9.5px;
  color: var(--dim);
}
.slider-row input[type='range'] {
  flex: 1;
  min-width: 0;
  accent-color: var(--accent);
}
.slider-row .mono {
  font-variant-numeric: tabular-nums;
  color: #9fb4c7;
}
.dim {
  font-size: 9.5px;
  color: #54687a;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.row {
  display: flex;
  gap: 6px;
  align-items: center;
  margin-top: 6px;
}
.row:first-child {
  margin-top: 0;
}

.grid3 {
  display: grid;
  grid-template-columns: 1fr 1fr 1fr;
  gap: 6px;
  margin-top: 8px;
}
.grid3 label {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 9.5px;
  color: var(--dim);
}

.grid2 {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}
.grid2 .btn {
  padding: 6px 8px;
}

.note {
  margin: 8px 0 0;
  font-size: 10px;
  line-height: 1.55;
  color: #6b7f93;
}
.note code {
  color: #7dd3fc;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.service-result {
  margin-top: 7px;
  font-size: 10px;
  color: #9fb4c7;
  background: #0c141d;
  border: 1px solid #17222e;
  border-radius: 4px;
  padding: 5px 7px;
  word-break: break-all;
  line-height: 1.45;
  max-height: 54px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
</style>

<style scoped>
.side-tabs {
  display: flex;
  gap: 4px;
  padding: 8px 10px 0;
  position: sticky;
  top: 0;
  z-index: 2;
  background: #0c131b;
  border-bottom: 1px solid var(--line);
}
.side-tabs button {
  flex: 1;
  padding: 6px 4px;
  border: 1px solid transparent;
  border-bottom: none;
  border-radius: 5px 5px 0 0;
  background: transparent;
  color: #6f8396;
  font-size: 11px;
  cursor: pointer;
}
.side-tabs button:hover {
  color: #b9d2e6;
  background: rgba(56, 189, 248, 0.04);
}
.side-tabs button.active {
  color: #7dd3fc;
  background: #0b141d;
  border-color: var(--line);
}
.tab-body {
  padding: 10px 12px 12px;
}
.empty {
  padding: 12px 0;
  color: #54687a;
  font-size: 10.5px;
  text-align: center;
}
.plugin-hint {
  margin: 0 0 8px;
  color: #5f7488;
  font-size: 10px;
  line-height: 1.5;
}
.plugin-block {
  display: block;
  margin-bottom: 8px;
}
.canvas-list {
  margin-top: 10px;
  padding-top: 8px;
  border-top: 1px dashed var(--line);
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.canvas-title {
  color: #5f7488;
  font-size: 10px;
}
.canvas-row {
  display: flex;
  align-items: center;
  gap: 8px;
  color: #a9bccd;
  font-size: 10.5px;
}
.canvas-row .mini {
  margin-left: auto;
}
</style>
