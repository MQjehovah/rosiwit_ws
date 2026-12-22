<template>
  <div class="app">
    <header class="topbar">
      <div class="brand">rosiwit<span>debug_hmi</span></div>
      <ConnectionPill />

      <div class="spacer" />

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
  </div>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'
import ConnectionPill from './components/ConnectionPill.vue'
import ControlPanel from './components/ControlPanel.vue'
import InspectorPanel from './components/InspectorPanel.vue'
import LogPanel from './components/LogPanel.vue'
import PluginOverlay from './components/PluginOverlay.vue'
import SceneView from './three/SceneView.vue'
import { dockPluginToCanvas, initHmi } from './ros/app'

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

onMounted(() => {
  loadLayout()
  window.addEventListener('resize', onWindowResize)
  initHmi()
})
onBeforeUnmount(() => {
  stopResize()
  window.removeEventListener('resize', onWindowResize)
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
</style>
