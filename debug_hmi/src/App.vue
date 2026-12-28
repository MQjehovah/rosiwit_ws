<template>
  <div class="app">
    <header class="topbar">
      <div class="brand">rosiwit<span>debug_hmi</span></div>
      <ConnectionPill />

      <div class="spacer" />

      <button class="panel-btn" @click="openPalette" title="命令面板 (Ctrl+K)">命令 Ctrl+K</button>
      <button class="panel-btn" :class="{ on: showLeft }" @click="showLeft = !showLeft" title="显示/隐藏左栏">
        左栏
      </button>
      <button class="panel-btn" :class="{ on: showRight }" @click="showRight = !showRight" title="显示/隐藏右栏">
        右栏
      </button>
    </header>

    <div
      class="work"
      :class="{ resizing: !!resizing }"
      :style="{
        gridTemplateColumns: `${showLeft ? leftWidth : 0}px ${
          showLeft ? SPLITTER : 0
        }px minmax(0, 1fr) ${showRight ? SPLITTER : 0}px ${showRight ? rightWidth : 0}px`,
      }"
    >
      <aside v-show="showLeft" class="left" :style="{ gridColumn: 1 }"><ControlPanel /></aside>
      <div
        v-show="showLeft"
        class="v-split"
        :class="{ dragging: resizing === 'left' }"
        :style="{ gridColumn: 2 }"
        title="拖动调整左栏宽度，双击重置"
        @pointerdown="startResize('left', $event)"
        @dblclick="resetSide('left')"
      />
      <main class="center" :style="{ gridColumn: 3 }">
        <div
          ref="sceneEl"
          class="scene"
          @dragover.prevent
          @drop.prevent="onDropPlugin"
        >
          <SceneView />
          <PluginOverlay />
        </div>
        <LogPanel />
      </main>
      <div
        v-show="showRight"
        class="v-split"
        :class="{ dragging: resizing === 'right' }"
        :style="{ gridColumn: 4 }"
        title="拖动调整右栏宽度，双击重置"
        @pointerdown="startResize('right', $event)"
        @dblclick="resetSide('right')"
      />
      <aside v-show="showRight" class="right" :style="{ gridColumn: 5 }"><InspectorPanel /></aside>
    </div>

    <div v-if="paletteOpen" class="cmdk-overlay" @click.self="closePalette">
      <div class="cmdk" role="dialog" aria-label="命令面板">
        <div class="cmdk-input-row">
          <span class="cmdk-prompt">⌘</span>
          <input
            ref="paletteInput"
            v-model="paletteQuery"
            class="cmdk-input"
            placeholder="搜索动作、插件、话题…"
            spellcheck="false"
            @keydown="onPaletteKeydown"
          />
        </div>
        <div class="cmdk-list">
          <button
            v-for="(item, i) in paletteItems"
            :key="item.id"
            class="cmdk-item"
            :class="{ active: i === paletteSelected }"
            @mousemove="paletteSelected = i"
            @click="runPaletteItem(item)"
          >
            <span class="cmdk-group">{{ item.group }}</span>
            <span class="cmdk-label">{{ item.label }}</span>
            <span class="cmdk-hint">{{ item.hint || '' }}</span>
          </button>
          <div v-if="!paletteItems.length" class="cmdk-empty">没有匹配项</div>
        </div>
        <div class="cmdk-foot">
          <span>↑↓ 选择</span>
          <span>Enter 执行</span>
          <span>Esc 关闭</span>
        </div>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import ConnectionPill from './components/ConnectionPill.vue'
import ControlPanel from './components/ControlPanel.vue'
import InspectorPanel from './components/InspectorPanel.vue'
import LogPanel from './components/LogPanel.vue'
import PluginOverlay from './components/PluginOverlay.vue'
import SceneView from './three/SceneView.vue'
import {
  dockPluginToCanvas,
  initHmi,
  refreshMaps,
  refreshTopics,
  selectRawTopic,
  setLayer,
  setPluginEnabled,
  state,
  toggleMeasure,
  undockPlugin,
  viewFit,
  viewShot,
  viewTop,
} from './ros/app'
import { isToolPluginKind } from './ros/poseTool'

const LAYOUT_KEY = 'hmi.layout.panels.v1'
const SPLITTER = 5
const MIN_LEFT = 220
const MIN_RIGHT = 240
const MIN_CENTER = 320
const MAX_SIDE = 640
const DEFAULT_LEFT = 300
const DEFAULT_RIGHT = 360

const showLeft = ref(true)
const showRight = ref(true)
const leftWidth = ref(DEFAULT_LEFT)
const rightWidth = ref(DEFAULT_RIGHT)
const sceneEl = ref<HTMLDivElement | null>(null)
const resizing = ref<'left' | 'right' | null>(null)

interface ResizeState {
  side: 'left' | 'right'
  startX: number
  startW: number
}

let drag: ResizeState | null = null

function clampWidth(side: 'left' | 'right', width: number): number {
  const min = side === 'left' ? MIN_LEFT : MIN_RIGHT
  const total = typeof window !== 'undefined' ? window.innerWidth : 1920
  const splitter = (showLeft.value ? SPLITTER : 0) + (showRight.value ? SPLITTER : 0)
  const other = side === 'left' ? (showRight.value ? rightWidth.value : 0) : showLeft.value ? leftWidth.value : 0
  const max = Math.max(min, Math.min(MAX_SIDE, total - other - splitter - MIN_CENTER))
  return Math.round(Math.max(min, Math.min(max, width)))
}

function loadLayout(): void {
  try {
    const raw = localStorage.getItem(LAYOUT_KEY)
    if (!raw) return
    const saved = JSON.parse(raw)
    if (Number.isFinite(saved?.left)) leftWidth.value = Number(saved.left)
    if (Number.isFinite(saved?.right)) rightWidth.value = Number(saved.right)
  } catch {
    /* ignore */
  }
  leftWidth.value = clampWidth('left', leftWidth.value)
  rightWidth.value = clampWidth('right', rightWidth.value)
}

function saveLayout(): void {
  try {
    localStorage.setItem(
      LAYOUT_KEY,
      JSON.stringify({ left: leftWidth.value, right: rightWidth.value }),
    )
  } catch {
    /* ignore */
  }
}

function onWindowResize(): void {
  leftWidth.value = clampWidth('left', leftWidth.value)
  rightWidth.value = clampWidth('right', rightWidth.value)
}

function startResize(side: 'left' | 'right', e: PointerEvent): void {
  if (e.button !== 0) return
  e.preventDefault()
  drag = {
    side,
    startX: e.clientX,
    startW: side === 'left' ? leftWidth.value : rightWidth.value,
  }
  resizing.value = side
  document.body.style.cursor = 'col-resize'
  document.body.style.userSelect = 'none'
  window.addEventListener('pointermove', onResizeMove)
  window.addEventListener('pointerup', stopResize)
  window.addEventListener('pointercancel', stopResize)
}

function onResizeMove(e: PointerEvent): void {
  if (!drag) return
  const dx = e.clientX - drag.startX
  if (drag.side === 'left') {
    leftWidth.value = clampWidth('left', drag.startW + dx)
  } else {
    rightWidth.value = clampWidth('right', drag.startW - dx)
  }
}

function stopResize(): void {
  window.removeEventListener('pointermove', onResizeMove)
  window.removeEventListener('pointerup', stopResize)
  window.removeEventListener('pointercancel', stopResize)
  if (!drag) return
  drag = null
  resizing.value = null
  document.body.style.cursor = ''
  document.body.style.userSelect = ''
  saveLayout()
}

function resetSide(side: 'left' | 'right'): void {
  if (side === 'left') leftWidth.value = clampWidth('left', DEFAULT_LEFT)
  else rightWidth.value = clampWidth('right', DEFAULT_RIGHT)
  saveLayout()
}

function onDropPlugin(e: DragEvent): void {
  const id = e.dataTransfer?.getData('text/plain') || ''
  if (!id || !sceneEl.value) return
  const rect = sceneEl.value.getBoundingClientRect()
  dockPluginToCanvas(id, e.clientX - rect.left - 20, e.clientY - rect.top - 16)
}

// ---------------------------------------------------------------- command palette

interface PaletteItem {
  id: string
  group: string
  label: string
  hint?: string
  run: () => void
}

const paletteOpen = ref(false)
const paletteQuery = ref('')
const paletteSelected = ref(0)
const paletteInput = ref<HTMLInputElement | null>(null)

const allPaletteItems = computed<PaletteItem[]>(() => {
  const items: PaletteItem[] = []
  let seq = 0
  const add = (group: string, label: string, hint: string, run: () => void) => {
    items.push({ id: `${group}-${label}-${seq++}`, group, label, hint, run })
  }
  add('界面', showLeft.value ? '隐藏左栏' : '显示左栏', '', () => (showLeft.value = !showLeft.value))
  add('界面', showRight.value ? '隐藏右栏' : '显示右栏', '', () => (showRight.value = !showRight.value))
  add('视图', '3D 顶视', 'T', () => viewTop())
  add('视图', '适配内容', 'F', () => viewFit())
  add('视图', state.view.follow ? '关闭跟随机器人' : '跟随机器人', '', () => {
    state.view.follow = !state.view.follow
  })
  add('视图', '测距', 'M', () => toggleMeasure())
  add('视图', '截图', '', () => viewShot())
  add('图层', `${state.layers.tf ? '关闭' : '开启'} TF 图层`, '', () => setLayer('tf', !state.layers.tf))
  add('图层', `${state.layers.logs ? '关闭' : '开启'} 日志订阅`, '', () => setLayer('logs', !state.layers.logs))
  add('图层', `${state.layers.trail ? '关闭' : '开启'} 轨迹`, '', () => setLayer('trail', !state.layers.trail))
  add('工具', '刷新话题列表', '', () => void refreshTopics())
  add('工具', '刷新地图列表', '', () => void refreshMaps())
  add('插件', '打开通用服务调用', '左栏插件页', () => {
    showLeft.value = true
    window.dispatchEvent(new CustomEvent('hmi:control-tab', { detail: 'plugins' }))
  })
  add('工具', '清空日志', '', () => {
    state.logs = []
  })
  for (const p of state.plugins) {
    if (p.kind !== 'resources') {
      add(
        '插件',
        `${p.enabled ? '停用' : '启用'} ${p.title}`,
        p.topic || (isToolPluginKind(p.kind) ? '工具插件' : ''),
        () => setPluginEnabled(p.id, !p.enabled),
      )
    }
    add(
      '插件',
      `${p.dock === 'canvas' ? '收回左栏' : '投到画布'} ${p.title}`,
      p.topic,
      () => {
        if (p.dock === 'canvas') undockPlugin(p.id)
        else dockPluginToCanvas(p.id)
      },
    )
  }
  for (const name of state.topicNames) {
    add('话题', `检查话题 ${name}`, state.topicTypes[name] || '', () => {
      showRight.value = true
      selectRawTopic(name)
      window.dispatchEvent(new CustomEvent('hmi:inspect-topic', { detail: name }))
    })
  }
  return items
})

const paletteItems = computed<PaletteItem[]>(() => {
  const q = paletteQuery.value.trim().toLowerCase()
  const tokens = q.split(/\s+/).filter(Boolean)
  const source = q
    ? allPaletteItems.value
    : allPaletteItems.value.filter((item) => item.group !== '话题')
  const filtered = tokens.length
    ? source.filter((item) =>
        tokens.every((t) => `${item.group} ${item.label} ${item.hint || ''}`.toLowerCase().includes(t)),
      )
    : source
  return filtered.slice(0, 120)
})

watch(paletteQuery, () => {
  paletteSelected.value = 0
})

function openPalette(): void {
  paletteOpen.value = true
  paletteQuery.value = ''
  paletteSelected.value = 0
  void nextTick(() => paletteInput.value?.focus())
}

function closePalette(): void {
  paletteOpen.value = false
}

function runPaletteItem(item?: PaletteItem): void {
  const target = item || paletteItems.value[paletteSelected.value]
  if (!target) return
  closePalette()
  target.run()
}

function onPaletteKeydown(e: KeyboardEvent): void {
  if (e.key === 'ArrowDown') {
    e.preventDefault()
    paletteSelected.value = Math.min(Math.max(0, paletteItems.value.length - 1), paletteSelected.value + 1)
  } else if (e.key === 'ArrowUp') {
    e.preventDefault()
    paletteSelected.value = Math.max(0, paletteSelected.value - 1)
  } else if (e.key === 'Enter') {
    e.preventDefault()
    runPaletteItem()
  } else if (e.key === 'Escape') {
    e.preventDefault()
    closePalette()
  }
}

function onWindowKeyDown(e: KeyboardEvent): void {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'k') {
    e.preventDefault()
    e.stopPropagation()
    if (paletteOpen.value) closePalette()
    else openPalette()
    return
  }
  if (!paletteOpen.value) return
  if (e.key === 'Escape') {
    e.preventDefault()
    e.stopPropagation()
    closePalette()
  }
}

onMounted(() => {
  loadLayout()
  window.addEventListener('resize', onWindowResize)
  window.addEventListener('keydown', onWindowKeyDown, true)
  initHmi()
})
onBeforeUnmount(() => {
  stopResize()
  window.removeEventListener('resize', onWindowResize)
  window.removeEventListener('keydown', onWindowKeyDown, true)
})
</script>

<style scoped>
.app {
  height: 100%;
  display: grid;
  grid-template-rows: 42px minmax(0, 1fr);
  background: var(--bg);
}

.topbar {
  display: flex;
  align-items: center;
  gap: 12px;
  padding: 0 12px;
  border-bottom: 1px solid var(--line);
  background: #0b1219;
  min-width: 0;
}

.brand {
  font-size: 13.5px;
  font-weight: 600;
  letter-spacing: 0.01em;
  color: #cfe4f5;
  white-space: nowrap;
}
.brand span {
  margin-left: 4px;
  color: var(--accent);
  font-weight: 700;
}

.spacer {
  flex: 1;
}

.panel-btn {
  padding: 3px 8px;
  border: 1px solid #223243;
  border-radius: 4px;
  background: transparent;
  color: #54687a;
  font-size: 10px;
  cursor: pointer;
}
.panel-btn:hover {
  border-color: #33506a;
  color: #b9d2e6;
}
.panel-btn.on {
  color: #9fb4c7;
  border-color: #2b4054;
}

.work {
  display: grid;
  grid-template-rows: minmax(0, 1fr);
  min-height: 0;
  min-width: 0;
}
.work.resizing {
  user-select: none;
}

.v-split {
  position: relative;
  min-width: 0;
  cursor: col-resize;
  touch-action: none;
  background: #0b1219;
  z-index: 6;
}
.v-split::after {
  content: '';
  position: absolute;
  top: 0;
  bottom: 0;
  left: 2px;
  width: 1px;
  background: #1d2a38;
  transition: background 0.12s ease;
}
.v-split:hover::after,
.v-split.dragging::after {
  background: var(--accent);
}

.left {
  min-width: 0;
  overflow-y: auto;
  border-right: 1px solid var(--line);
  background: #0c131b;
}
.center {
  min-width: 0;
  min-height: 0;
  position: relative;
  display: flex;
  flex-direction: column;
}

.scene {
  flex: 1;
  min-height: 0;
  position: relative;
}
.right {
  min-width: 0;
  min-height: 0;
  overflow: hidden;
}

.cmdk-overlay {
  position: fixed;
  inset: 0;
  z-index: 100;
  display: flex;
  justify-content: center;
  align-items: flex-start;
  padding-top: 11vh;
  background: rgba(2, 6, 10, 0.52);
  backdrop-filter: blur(2px);
}
.cmdk {
  width: min(620px, calc(100vw - 32px));
  max-height: 70vh;
  display: flex;
  flex-direction: column;
  overflow: hidden;
  border: 1px solid #294055;
  border-radius: 10px;
  background: #0c141d;
  box-shadow: 0 24px 70px rgba(0, 0, 0, 0.65);
}
.cmdk-input-row {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 10px 12px;
  border-bottom: 1px solid var(--line);
}
.cmdk-prompt {
  color: var(--accent);
  font-size: 14px;
}
.cmdk-input {
  flex: 1;
  min-width: 0;
  border: 0;
  outline: none;
  background: transparent;
  color: #e2f0fb;
  font-size: 14px;
}
.cmdk-input::placeholder {
  color: #54687a;
}
.cmdk-list {
  flex: 1;
  min-height: 0;
  overflow: auto;
  padding: 5px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.cmdk-item {
  display: grid;
  grid-template-columns: 44px minmax(0, 1fr) auto;
  gap: 8px;
  align-items: center;
  width: 100%;
  padding: 7px 8px;
  border: 1px solid transparent;
  border-radius: 5px;
  background: transparent;
  color: #b9cedf;
  text-align: left;
  cursor: pointer;
}
.cmdk-item.active {
  border-color: rgba(56, 189, 248, 0.35);
  background: rgba(56, 189, 248, 0.12);
  color: #e2f3ff;
}
.cmdk-group {
  color: #5f7a92;
  font-size: 9.5px;
}
.cmdk-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-size: 12px;
}
.cmdk-hint {
  max-width: 210px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: #60788e;
  font-size: 9.5px;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.cmdk-empty {
  padding: 22px 12px;
  text-align: center;
  color: var(--dim);
  font-size: 11px;
}
.cmdk-foot {
  display: flex;
  gap: 14px;
  padding: 7px 12px;
  border-top: 1px solid var(--line);
  color: #54687a;
  font-size: 9.5px;
}
</style>
