<template>
  <section
    ref="panelEl"
    class="log-panel"
    :class="{ collapsed, resizing: !!drag }"
    :style="{ height: collapsed ? '32px' : `${height}px` }"
  >
    <div
      v-if="!collapsed"
      class="log-resizer"
      title="拖动调整日志高度，双击重置"
      @pointerdown="startResize"
      @dblclick="resetHeight"
    />
    <div class="log-bar">
      <button class="toggle" type="button" @click="collapsed = !collapsed">
        {{ collapsed ? '▲ 日志' : '▼ 日志' }}
      </button>
      <span v-if="errorCount" class="err">错误 {{ errorCount }}</span>
      <span class="spacer" />
      <template v-if="!collapsed">
        <select v-model="moduleFilter" class="filter" title="按模块筛选">
          <option value="all">全部模块</option>
          <option value="__local__">本机</option>
          <option v-for="m in modules" :key="m" :value="m">{{ m }}</option>
        </select>
        <select v-model="state.logFilter" class="filter" title="按等级筛选">
          <option value="all">全部等级</option>
          <option value="info">info</option>
          <option value="warn">warn</option>
          <option value="error">error</option>
        </select>
        <input
          v-model="search"
          class="log-search"
          placeholder="搜索 / 正则…"
          spellcheck="false"
          title="支持正则（如 error|timeout）"
        />
        <label class="regex-toggle" title="把搜索框当作正则表达式">
          <input v-model="useRegex" type="checkbox" /> 正则
        </label>
        <button class="mini" :class="{ on: state.pausedLogs }" @click="state.pausedLogs = !state.pausedLogs">
          {{ state.pausedLogs ? '继续' : '暂停' }}
        </button>
        <button class="mini" :disabled="!filteredLogs.length" @click="exportLogs">导出</button>
        <button class="mini" @click="state.logs = []">清空</button>
      </template>
    </div>

    <div v-show="!collapsed" class="log-body">
      <div v-if="!state.layers.logs" class="prompt">
        未订阅 <code>/rosout_agg</code>
        <button class="mini" @click="setLayer('logs', true)">订阅</button>
      </div>

      <div class="logs">
        <div v-for="line in filteredLogs" :key="line.id" class="log" :class="line.level">
          <span class="time">{{ clock(line.time) }}</span>
          <span
            v-if="line.source"
            class="src"
            :title="`点击静音 ${line.source}`"
            @click="muteSource(line.source)"
          >
            {{ line.source }}
          </span>
          <span class="text">{{ line.text }}</span>
          <span v-if="line.count > 1" class="count">×{{ line.count }}</span>
        </div>
        <div v-if="!filteredLogs.length" class="empty">暂无日志</div>
      </div>

      <div v-if="state.mutedSources.length" class="muted-row">
        <span class="muted-label">已静音</span>
        <button
          v-for="source in state.mutedSources"
          :key="source"
          class="muted-chip"
          :title="`恢复 ${source}`"
          @click="unmuteSource(source)"
        >
          {{ source }} ×
        </button>
        <button class="muted-chip clear" @click="clearMutedSources">全部恢复</button>
      </div>
    </div>
  </section>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  clearMutedSources,
  muteSource,
  setLayer,
  state,
  unmuteSource,
} from '../ros/app'

const HEIGHT_KEY = 'hmi.layout.logHeight'
const DEFAULT_HEIGHT = 190
const MIN_HEIGHT = 90
const MIN_SCENE_HEIGHT = 140

const collapsed = ref(false)
const moduleFilter = ref('all')
const search = ref('')
const useRegex = ref(false)
const panelEl = ref<HTMLElement | null>(null)
const height = ref(DEFAULT_HEIGHT)
const drag = ref<{ startY: number; startH: number; maxH: number } | null>(null)

function loadHeight(): void {
  try {
    const saved = Number(localStorage.getItem(HEIGHT_KEY))
    if (Number.isFinite(saved) && saved >= MIN_HEIGHT) {
      height.value = saved
    }
  } catch {
    /* ignore */
  }
}
loadHeight()

function maxHeight(): number {
  const parent = panelEl.value?.parentElement
  const available = parent ? parent.getBoundingClientRect().height : window.innerHeight - 42
  return Math.max(MIN_HEIGHT, Math.floor(available - MIN_SCENE_HEIGHT))
}

function saveHeight(): void {
  try {
    localStorage.setItem(HEIGHT_KEY, String(height.value))
  } catch {
    /* ignore */
  }
}

function startResize(e: PointerEvent): void {
  if (e.button !== 0) return
  e.preventDefault()
  drag.value = { startY: e.clientY, startH: height.value, maxH: maxHeight() }
  document.body.style.cursor = 'ns-resize'
  document.body.style.userSelect = 'none'
  window.addEventListener('pointermove', onResizeMove)
  window.addEventListener('pointerup', stopResize)
  window.addEventListener('pointercancel', stopResize)
}

function onResizeMove(e: PointerEvent): void {
  if (!drag.value) return
  const next = drag.value.startH - (e.clientY - drag.value.startY)
  height.value = Math.round(Math.max(MIN_HEIGHT, Math.min(drag.value.maxH, next)))
}

function stopResize(): void {
  window.removeEventListener('pointermove', onResizeMove)
  window.removeEventListener('pointerup', stopResize)
  window.removeEventListener('pointercancel', stopResize)
  if (!drag.value) return
  drag.value = null
  document.body.style.cursor = ''
  document.body.style.userSelect = ''
  saveHeight()
}

function resetHeight(): void {
  height.value = Math.max(MIN_HEIGHT, Math.min(maxHeight(), DEFAULT_HEIGHT))
  saveHeight()
}

function fitHeight(): void {
  height.value = Math.round(Math.max(MIN_HEIGHT, Math.min(maxHeight(), height.value)))
}

onMounted(() => {
  fitHeight()
  window.addEventListener('resize', fitHeight)
})

onBeforeUnmount(() => {
  window.removeEventListener('resize', fitHeight)
  stopResize()
})

const modules = computed(() =>
  Array.from(new Set(state.logs.map((l) => l.source).filter((x): x is string => !!x))).sort(),
)

const errorCount = computed(() => state.logs.filter((l) => l.level === 'error').length)

const filteredLogs = computed(() => {
  const muted = new Set(state.mutedSources)
  const q = search.value.trim()
  let re: RegExp | null = null
  if (q && useRegex.value) {
    try {
      re = new RegExp(q, 'i')
    } catch {
      re = null
    }
  }
  return state.logs.filter((l) => {
    if (state.logFilter !== 'all' && l.level !== state.logFilter) return false
    if (moduleFilter.value === '__local__') {
      if (l.source) return false
    } else if (moduleFilter.value !== 'all' && l.source !== moduleFilter.value) {
      return false
    }
    if (l.source && muted.has(l.source)) return false
    if (q) {
      const hay = `${l.source || ''} ${l.text}`
      if (re) {
        if (!re.test(hay)) return false
      } else if (!hay.toLowerCase().includes(q.toLowerCase())) {
        return false
      }
    }
    return true
  })
})

function exportLogs(): void {
  const lines = filteredLogs.value
    .slice()
    .reverse()
    .map((l) => {
      const d = new Date(l.time)
      const iso = d.toISOString()
      const src = l.source ? ` [${l.source}]` : ''
      const cnt = l.count > 1 ? ` ×${l.count}` : ''
      return `${iso} ${l.level.toUpperCase()}${src} ${l.text}${cnt}`
    })
  const blob = new Blob([lines.join('\n') + '\n'], { type: 'text/plain;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  const ts = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)
  a.href = url
  a.download = `debug_hmi_logs_${ts}.txt`
  a.click()
  setTimeout(() => URL.revokeObjectURL(url), 1000)
}

function clock(time: number): string {
  const d = new Date(time)
  const pad = (n: number, w = 2) => String(n).padStart(w, '0')
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}`
}
</script>

<style scoped>
.log-panel {
  position: relative;
  flex: none;
  display: flex;
  flex-direction: column;
  height: 190px;
  border-top: 1px solid var(--line);
  background: #0a1118;
  min-height: 0;
}

.log-panel.collapsed {
  height: 32px;
}

.log-resizer {
  position: absolute;
  top: -3px;
  left: 0;
  right: 0;
  height: 7px;
  cursor: ns-resize;
  touch-action: none;
  z-index: 6;
}
.log-resizer::after {
  content: '';
  position: absolute;
  left: 0;
  right: 0;
  top: 3px;
  height: 1px;
  background: transparent;
  transition: background 0.12s ease;
}
.log-resizer:hover::after,
.log-panel.resizing .log-resizer::after {
  background: var(--accent);
}

.log-bar {
  flex: none;
  height: 32px;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 0 10px;
  border-bottom: 1px solid rgba(30, 42, 56, 0.55);
  background: #0c141d;
  font-size: 10.5px;
  color: var(--dim);
}

.toggle {
  border: 0;
  background: transparent;
  color: #a9bccd;
  font-size: 10.5px;
  font-weight: 600;
  letter-spacing: 0.05em;
  cursor: pointer;
  padding: 0;
}

.toggle:hover {
  color: #e2f3ff;
}

.err {
  padding: 1px 6px;
  border-radius: 8px;
  background: rgba(248, 113, 113, 0.14);
  border: 1px solid rgba(248, 113, 113, 0.35);
  color: #fca5a5;
  font-size: 9.5px;
}

.spacer {
  flex: 1;
}

.filter {
  background: #0b141d;
  border: 1px solid var(--line);
  color: var(--text);
  border-radius: 4px;
  padding: 1px 4px;
  font-size: 10px;
}

.log-search {
  width: 130px;
  background: #0b141d;
  border: 1px solid var(--line);
  color: var(--text);
  border-radius: 4px;
  padding: 1px 5px;
  font-size: 10px;
  outline: none;
}
.log-search:focus {
  border-color: #3b6d8d;
}
.regex-toggle {
  display: flex;
  align-items: center;
  gap: 2px;
  font-size: 9.5px;
  color: #7e91a4;
  cursor: pointer;
  white-space: nowrap;
}

.mini {
  border: 1px solid var(--line);
  background: #0b141d;
  color: #9fb4c7;
  border-radius: 4px;
  padding: 1px 7px;
  font-size: 10px;
  cursor: pointer;
}

.mini:hover {
  color: #e2f3ff;
  border-color: #3b6d8d;
}

.mini.on {
  color: #fbbf24;
  border-color: #7a5a1d;
}

.log-body {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 2px 10px 4px;
}

.prompt {
  flex: none;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 5px 0;
  font-size: 10.5px;
  color: #7e91a4;
}

.prompt code {
  color: #7dd3fc;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.logs {
  flex: 1;
  overflow: auto;
  font-size: 10.5px;
  line-height: 1.55;
}

.log {
  display: flex;
  gap: 6px;
  padding: 1px 0;
  color: #9fb4c7;
  border-bottom: 1px solid rgba(30, 42, 56, 0.35);
}

.log .time {
  flex: none;
  color: #4f6375;
  font-variant-numeric: tabular-nums;
}

.log .src {
  flex: none;
  color: #7dd3fc;
  cursor: pointer;
}

.log .src:hover {
  text-decoration: underline;
}

.log .count {
  flex: none;
  margin-left: auto;
  color: #fbbf24;
  font-variant-numeric: tabular-nums;
}

.log .text {
  word-break: break-word;
  min-width: 0;
}

.log.warn {
  color: #fcd34d;
}

.log.error {
  color: #fca5a5;
}

.empty {
  color: var(--dim);
  padding: 10px 4px;
  font-size: 11px;
}

.muted-row {
  flex: none;
  display: flex;
  align-items: center;
  gap: 4px;
  flex-wrap: wrap;
  padding-top: 4px;
  border-top: 1px solid rgba(30, 42, 56, 0.5);
}

.muted-label {
  font-size: 9.5px;
  color: var(--dim);
}

.muted-chip {
  padding: 1px 6px;
  border: 1px solid #2a3a4b;
  border-radius: 9px;
  background: #0c141d;
  color: #7e91a4;
  font-size: 9.5px;
  cursor: pointer;
}

.muted-chip:hover {
  color: #cfe4f5;
  border-color: #3a536a;
}

.muted-chip.clear {
  color: #7dd3fc;
}
</style>
