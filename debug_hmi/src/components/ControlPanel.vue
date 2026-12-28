<template>
  <div class="control-panel">
    <div class="side-tabs">
      <button :class="{ active: tab === 'topics' }" @click="tab = 'topics'">话题</button>
      <button :class="{ active: tab === 'plugins' }" @click="tab = 'plugins'">插件</button>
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
      <p class="plugin-hint">插件统一管理：可启用/停用、上下调整顺序；拖 ⠿ 到中间画布。</p>

      <PluginCard
        v-for="p in leftPlugins"
        :key="p.id"
        :plugin="p"
        mode="sidebar"
        class="plugin-block"
        @toggle="setPluginEnabled(p.id, $event)"
        @move="movePluginOrder(p.id, $event)"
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

  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import {
  addDisplay,
  changeDisplaySource,
  dockPluginToCanvas,
  grabTopic,
  loadPcdIntoDisplay,
  movePluginOrder,
  openImagePreview,
  refreshTopics,
  removeDisplay,
  setDisplayCache,
  setDisplayPointSize,
  setPluginEnabled,
  state,
  toggleDisplay,
  undockPlugin,
  updateDisplay,
  type DisplayItem,
  type PluginItem,
  type RendererKind,
} from '../ros/app'
import PluginCard from './plugins/PluginCard.vue'

const tab = ref<'topics' | 'plugins'>('topics')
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

function ageText(age: number): string {
  if (age < 0) return '—'
  if (age < 1000) return `${age}ms`
  return `${(age / 1000).toFixed(1)}s`
}

const gridInfo = computed(() => {
  if (!state.gridTime) return ''
  return `${(state.gridCells / 1e6).toFixed(1)}M 格 · ${ageText(Date.now() - state.gridTime)}前`
})

function onControlTabEvent(e: Event): void {
  const tabName = (e as CustomEvent<string>).detail
  if (tabName === 'topics' || tabName === 'plugins') {
    tab.value = tabName
  }
}

onMounted(() => {
  window.addEventListener('hmi:control-tab', onControlTabEvent)
})

onBeforeUnmount(() => {
  window.removeEventListener('hmi:control-tab', onControlTabEvent)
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
