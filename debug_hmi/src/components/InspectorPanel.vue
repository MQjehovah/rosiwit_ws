<template>
  <div class="inspector">
    <div class="tabs">
      <button :class="{ active: tab === 'topics' }" @click="tab = 'topics'">话题</button>
      <button :class="{ active: tab === 'message' }" @click="tab = 'message'">消息</button>
      <button :class="{ active: tab === 'tf' }" @click="tab = 'tf'">
        TF
        <span v-if="missingFrames.length" class="tab-badge">{{ missingFrames.length }}</span>
      </button>
    </div>

    <!-- 话题 -->
    <div v-show="tab === 'topics'" class="tab-body">
      <div class="row">
        <input v-model="search" class="input grow" placeholder="过滤话题…" spellcheck="false" />
        <button class="btn tiny" :disabled="state.topicScanning" @click="refreshTopics">
          {{ state.topicScanning ? '扫描中…' : '扫描全部' }}
        </button>
      </div>
      <div class="row sub-row">
        <label class="live-toggle">
          <input v-model="liveOnly" type="checkbox" /> 只看活跃
        </label>
        <span class="count">活跃 {{ activeCount }} / 共 {{ allTopicCount }}</span>
      </div>
      <table class="topics">
        <thead>
          <tr>
            <th>话题</th>
            <th class="num" title="最近约 4 秒平滑接收频率">频率</th>
            <th class="num" title="连续无消息超时窗口；显示剩余 / 总 TTL">TTL</th>
          </tr>
        </thead>
        <tbody>
          <tr
            v-for="topic in visibleTopics"
            :key="topic.name"
            :class="{
              selected: state.rawTopic === topic.name,
              active: topic.active,
              stale: topic.hasStat && !topic.active,
            }"
            @click="inspect(topic.name)"
          >
            <td class="name">
              <span class="live-dot" :class="dotClass(topic)" />
              <span class="topic-name">{{ topic.name }}</span>
              <span class="type">
                {{ topic.type || '—' }}
                <template v-if="topic.hasStat">
                  · 最后 {{ ageText(topic.age) }} · 帧 {{ sizeText(topic.size) }}
                </template>
                <template v-if="topic.count > 0"> · {{ topic.count.toLocaleString() }} 条</template>
                <template v-if="topic.encodeMs > 0"> · 编码 {{ topic.encodeMs.toFixed(1) }}ms</template>
                <template v-if="topic.dropped > 0"> · 丢 {{ topic.dropped }}</template>
                <template v-if="topic.queueBytes > 0">
                  · 队列 {{ (topic.queueBytes / 1024).toFixed(0) }}KB
                </template>
              </span>
            </td>
            <td class="num">{{ topic.hasStat ? `${topic.hz.toFixed(1)} Hz` : '—' }}</td>
            <td class="num" :title="ttlTitle(topic)">
              <template v-if="topic.hasStat && topic.age >= 0">
                <b :class="ttlClass(topic)">
                  {{ topic.active ? `${remainingSec(topic).toFixed(1)}s` : '超时' }}
                </b>
                <span class="ttl-total"> / {{ (topic.ttl / 1000).toFixed(1) }}s</span>
              </template>
              <template v-else>—</template>
            </td>
          </tr>
          <tr v-if="!visibleTopics.length">
            <td colspan="3" class="empty-row">无匹配话题</td>
          </tr>
        </tbody>
      </table>
      <p class="note">
        频率为最近约 4 秒平滑接收频率；TTL 为约 3 个消息周期的超时窗口（2~10s），显示剩余 / 总 TTL。
        点击行订阅并在「消息」里看最新一条；「扫描全部」会短暂查询设备话题列表。
      </p>
    </div>

    <!-- 消息 -->
    <div v-show="tab === 'message'" class="tab-body">
      <div class="row">
        <input
          v-model="messageTopic"
          class="input grow"
          list="hmi-topics"
          placeholder="/topic"
          spellcheck="false"
        />
        <datalist id="hmi-topics">
          <option v-for="name in state.topicNames" :key="name" :value="name" />
        </datalist>
        <button class="btn tiny" @click="subscribe(messageTopic)">订阅</button>
      </div>
      <div class="row meta">
        <span class="mono">{{ state.rawTopic || '—' }}</span>
        <span>{{ topicType(state.rawTopic) }}</span>
        <label class="pause">
          <input v-model="state.rawPaused" type="checkbox" /> 暂停
        </label>
        <button class="btn tiny" :disabled="!state.rawText" @click="copyRaw">复制</button>
      </div>
      <pre class="raw">{{ state.rawText || '等待消息…' }}</pre>
    </div>

    <!-- TF / 坐标系检查 -->
    <div v-show="tab === 'tf'" class="tab-body">
      <div class="row sub-row">
        <span>TF 边 {{ state.tfEdges.length }} 条 · frame {{ state.frames.length }} 个</span>
        <span class="count">v{{ state.tfVersion }}</span>
      </div>
      <div v-if="missingFrames.length" class="tf-warn">
        缺少期望 frame：{{ missingFrames.join(', ') }}
      </div>
      <div v-if="mapPose" class="tf-pose">
        <span>map→base：</span>
        <span class="mono">
          x {{ mapPose.x.toFixed(2) }} y {{ mapPose.y.toFixed(2) }} z {{ mapPose.z.toFixed(2) }}
        </span>
        <span class="mono">
          rpy {{ deg(mapPose.rpy[0]) }}° {{ deg(mapPose.rpy[1]) }}° {{ deg(mapPose.rpy[2]) }}°
        </span>
      </div>
      <div v-if="tfTreeRows.length" class="tf-tree-box">
        <div class="tf-tree-head">TF 树（点击节点高亮对应边）</div>
        <div class="tf-tree">
          <div
            v-for="row in tfTreeRows"
            :key="row.key"
            class="tf-tree-row"
            :class="{ selected: selectedFrame === row.node, leaf: !row.hasChildren }"
            :style="{ paddingLeft: `${row.depth * 14 + 2}px` }"
            @click="selectedFrame = row.node"
          >
            <span class="tf-branch">{{ row.depth ? '└' : '●' }}</span>
            <span class="tf-node">{{ row.node }}</span>
            <span v-if="row.edge" class="tf-tag" :class="{ stat: row.edge.is_static }">
              {{ row.edge.is_static ? 'static' : 'dynamic' }}
            </span>
            <span v-if="row.edge" class="tf-age">{{ stampText(row.edge.stamp) }}</span>
          </div>
        </div>
      </div>
      <div class="tf-list">
        <div
          v-for="e in state.tfEdges"
          :key="`${e.parent}>${e.child}`"
          class="tf-row"
          :class="{ selected: selectedFrame === e.child || selectedFrame === e.parent }"
        >
          <div class="tf-head">
            <span class="tf-child">{{ e.child }}</span>
            <span class="dim">←</span>
            <span class="tf-parent">{{ e.parent }}</span>
            <span class="tf-tag" :class="{ stat: e.is_static }">{{ e.is_static ? 'static' : 'dynamic' }}</span>
            <span class="tf-age">{{ stampText(e.stamp) }}</span>
          </div>
          <div class="tf-val mono">
            xyz {{ e.t[0].toFixed(3) }} {{ e.t[1].toFixed(3) }} {{ e.t[2].toFixed(3) }}
          </div>
          <div class="tf-val mono">
            rpy {{ deg(e.rpy[0]) }}° {{ deg(e.rpy[1]) }}° {{ deg(e.rpy[2]) }}°
          </div>
        </div>
        <div v-if="!state.tfEdges.length" class="empty">等待 /tf …</div>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import {
  pushLog,
  refreshTopics as refreshRosTopics,
  ros,
  selectRawTopic,
  state,
  tfTree,
  topicType,
} from '../ros/app'
import { quatToRpy } from '../ros/tf'

const tab = ref<'topics' | 'message' | 'tf'>('topics')
const search = ref('')
const messageTopic = ref(state.rawTopic || '/slam/info')
const liveOnly = ref(false)
const selectedFrame = ref('')

interface TfTreeRow {
  key: string
  node: string
  depth: number
  edge: (typeof state.tfEdges)[number] | null
  hasChildren: boolean
}

const tfTreeRows = computed<TfTreeRow[]>(() => {
  void state.tfVersion
  const edges = state.tfEdges
  if (!edges.length) return []
  const nodes = new Set<string>()
  const childSet = new Set<string>()
  const children = new Map<string, Array<(typeof state.tfEdges)[number]>>()
  for (const e of edges) {
    nodes.add(e.parent)
    nodes.add(e.child)
    childSet.add(e.child)
    const list = children.get(e.parent) ?? []
    list.push(e)
    children.set(e.parent, list)
  }
  const roots = [...nodes].filter((n) => !childSet.has(n)).sort((a, b) => a.localeCompare(b))
  if (!roots.length) roots.push(...[...nodes].sort((a, b) => a.localeCompare(b)))
  const rows: TfTreeRow[] = []
  const seen = new Set<string>()
  const walk = (node: string, depth: number, edge: (typeof state.tfEdges)[number] | null, path: Set<string>) => {
    if (seen.has(node) || path.has(node)) return
    seen.add(node)
    const kids = (children.get(node) ?? []).slice().sort((a, b) => a.child.localeCompare(b.child))
    rows.push({ key: `${edge?.parent ?? 'root'}>${node}`, node, depth, edge, hasChildren: kids.length > 0 })
    const nextPath = new Set(path)
    nextPath.add(node)
    for (const k of kids) walk(k.child, depth + 1, k, nextPath)
  }
  for (const r of roots) walk(r, 0, null, new Set())
  // 处理环形/断链里未遍历到的边
  for (const e of edges) {
    if (!seen.has(e.child)) walk(e.child, 0, e, new Set())
  }
  return rows
})

interface TopicRow {
  name: string
  type: string
  hz: number
  size: number
  age: number
  ttl: number
  active: boolean
  hasStat: boolean
  count: number
  subscribed: boolean
  encodeMs: number
  dropped: number
  queueBytes: number
}

const allTopics = computed<TopicRow[]>(() => {
  const names = new Set<string>([...Object.keys(state.stats), ...state.topicNames])
  const query = search.value.trim().toLowerCase()
  const rows: TopicRow[] = []
  for (const name of names) {
    if (query && !name.toLowerCase().includes(query)) continue
    const stat = state.stats[name]
    rows.push({
      name,
      type: topicType(name),
      hz: stat?.hz ?? 0,
      size: stat?.size ?? 0,
      age: stat?.age ?? -1,
      ttl: stat?.ttl ?? 3000,
      active: stat?.active ?? false,
      hasStat: !!stat,
      count: stat?.count ?? 0,
      subscribed: ros.isSubscribed(name),
      encodeMs: stat?.encodeMs ?? 0,
      dropped: stat?.dropped ?? 0,
      queueBytes: stat?.queueBytes ?? 0,
    })
  }
  // 固定按名字排序，不随活跃状态重排，避免列表来回跳动
  rows.sort((a, b) => a.name.localeCompare(b.name))
  return rows
})

const allTopicCount = computed(() => allTopics.value.length)
const activeCount = computed(() => allTopics.value.filter((row) => row.active).length)

const visibleTopics = computed<TopicRow[]>(() => {
  if (!liveOnly.value) return allTopics.value
  return allTopics.value.filter((row) => row.active || row.subscribed)
})

function remainingSec(topic: TopicRow): number {
  return Math.max(0, (topic.ttl - topic.age) / 1000)
}

function dotClass(topic: TopicRow): string {
  if (!topic.hasStat || topic.age < 0) return ''
  if (!topic.active) return 'stale'
  return remainingSec(topic) < (topic.ttl / 1000) * 0.25 ? 'on warn' : 'on'
}

function ttlClass(topic: TopicRow): string {
  if (!topic.active) return 'bad'
  return remainingSec(topic) < (topic.ttl / 1000) * 0.25 ? 'warn' : 'ok'
}

function ttlTitle(topic: TopicRow): string {
  if (!topic.hasStat || topic.age < 0) return '暂无数据'
  return `上次消息 ${ageText(topic.age)} 前 · TTL ${(topic.ttl / 1000).toFixed(1)}s${
    topic.active ? '' : '（已超时）'
  }`
}

function sizeText(bytes: number): string {
  if (!Number.isFinite(bytes) || bytes <= 0) return '—'
  if (bytes >= 1024 * 1024) return `${(bytes / 1024 / 1024).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${Math.round(bytes)} B`
}

function ageText(age: number): string {
  if (!Number.isFinite(age) || age < 0) return '—'
  if (age < 1000) return `${Math.round(age)}ms`
  if (age < 60000) return `${(age / 1000).toFixed(1)}s`
  return `${(age / 60000).toFixed(1)}m`
}

function stampText(stampSec: number): string {
  if (!stampSec) return '—'
  return ageText(Date.now() - stampSec * 1000)
}

function deg(rad: number): string {
  return ((rad * 180) / Math.PI).toFixed(1)
}

const missingFrames = computed(() => {
  const expected = ['map', 'base_link', 'lidar']
  return expected.filter((f) => !state.frames.includes(f))
})

const mapPose = computed(() => {
  // 读取 version 触发响应式刷新
  void state.tfVersion
  const tf = tfTree.lookup('map', 'base_link') ?? tfTree.lookup('map', 'base_footprint')
  if (!tf) return null
  return { x: tf.t[0], y: tf.t[1], z: tf.t[2], rpy: quatToRpy(tf.q) }
})

let tempUnsub: (() => void) | null = null
let lastFormat = 0

function sanitize(value: any, depth = 0): any {
  if (value === null || value === undefined) return value
  if (Array.isArray(value)) {
    if (value.length > 24) {
      return [...value.slice(0, 12).map((v) => sanitize(v, depth + 1)), `… 共 ${value.length} 项`]
    }
    return value.map((v) => sanitize(v, depth + 1))
  }
  if (typeof value === 'string' && value.length > 240) {
    return `${value.slice(0, 240)}…（${value.length} 字符）`
  }
  if (typeof value === 'object') {
    if (depth > 6) return '{…}'
    const out: Record<string, any> = {}
    for (const [k, v] of Object.entries(value)) out[k] = sanitize(v, depth + 1)
    return out
  }
  return value
}

function subscribe(topic: string): void {
  const name = topic.trim()
  if (!name) return
  messageTopic.value = name
  selectRawTopic(name)
  tab.value = 'message'
  if (!ros.isSubscribed(name)) {
    const type = topicType(name)
    ros.subscribe(name, { throttle: 300, queue: 1, ...(type ? { type } : {}) })
  }
  tempUnsub?.()
  tempUnsub = ros.onTopic(name, (msg) => {
    if (state.rawPaused) return
    const now = performance.now()
    if (now - lastFormat < 250) return
    lastFormat = now
    try {
      state.rawText = JSON.stringify(sanitize(msg), null, 1)
      state.rawTime = Date.now()
    } catch {
      state.rawText = '(消息无法序列化)'
    }
  })
}

function inspect(topic: string): void {
  subscribe(topic)
}

function onInspectTopic(e: Event): void {
  const topic = (e as CustomEvent<string>).detail
  if (typeof topic === 'string' && topic) subscribe(topic)
}

async function refreshTopics(): Promise<void> {
  await refreshRosTopics()
}

async function copyRaw(): Promise<void> {
  try {
    await navigator.clipboard.writeText(state.rawText)
    pushLog('info', '已复制当前消息')
  } catch {
    pushLog('warn', '复制失败（浏览器不允许剪贴板）')
  }
}

watch(
  () => state.rawTopic,
  (topic) => {
    if (topic) messageTopic.value = topic
  },
)

onMounted(() => window.addEventListener('hmi:inspect-topic', onInspectTopic))
onBeforeUnmount(() => {
  tempUnsub?.()
  window.removeEventListener('hmi:inspect-topic', onInspectTopic)
})
</script>

<style scoped>
.inspector {
  display: flex;
  flex-direction: column;
  height: 100%;
  min-height: 0;
  background: var(--panel);
  border-left: 1px solid var(--line);
}

.tabs {
  display: flex;
  border-bottom: 1px solid var(--line);
  flex: none;
}
.tabs button {
  flex: 1;
  padding: 8px 0;
  font-size: 12px;
  color: var(--dim);
  border: 0;
  border-bottom: 2px solid transparent;
  background: transparent;
}
.tabs button.active {
  color: var(--text);
  border-bottom-color: var(--accent);
}
.tab-badge {
  display: inline-block;
  margin-left: 4px;
  min-width: 15px;
  padding: 0 4px;
  border-radius: 8px;
  background: rgba(248, 113, 113, 0.18);
  color: #fca5a5;
  font-size: 10px;
}

.tab-body {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 8px;
  gap: 6px;
  overflow: hidden;
}

.row {
  display: flex;
  gap: 6px;
  align-items: center;
  flex: none;
}
.prompt {
  display: flex;
  align-items: center;
  gap: 7px;
  flex: none;
  padding: 6px 8px;
  border: 1px dashed #2a3d4f;
  border-radius: 5px;
  background: #0b141d;
  font-size: 10px;
  color: #7e91a4;
}
.prompt code {
  color: #7dd3fc;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.prompt .btn {
  margin-left: auto;
}
.sub-row {
  justify-content: space-between;
  font-size: 10px;
  color: var(--dim);
}
.live-toggle {
  display: flex;
  align-items: center;
  gap: 4px;
  font-size: 10px;
  cursor: pointer;
}
.live-toggle input {
  margin: 0;
  accent-color: var(--accent);
}
.count {
  font-variant-numeric: tabular-nums;
  color: #54687a;
}
.grow {
  flex: 1;
  min-width: 0;
}

.topics {
  width: 100%;
  border-collapse: collapse;
  font-size: 10.5px;
  display: block;
  overflow: auto;
  flex: 1;
}
.topics thead {
  position: sticky;
  top: 0;
  background: var(--panel);
  z-index: 1;
}
.topics th {
  text-align: left;
  font-weight: 500;
  color: var(--dim);
  padding: 3px 4px;
  border-bottom: 1px solid var(--line);
  white-space: nowrap;
}
.topics th.num,
.topics td.num {
  text-align: right;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}
.topics td {
  padding: 3px 4px;
  border-bottom: 1px solid rgba(30, 42, 56, 0.5);
  vertical-align: top;
}
.topics tr {
  cursor: pointer;
}
.topics tbody tr:hover {
  background: rgba(56, 189, 248, 0.06);
}
.topics tr.selected {
  background: rgba(56, 189, 248, 0.1);
}
.topics tr.active .name {
  color: var(--text);
}
.topics tr.stale .name {
  color: #6f8396;
}
.topics td b.ok {
  color: #6ee7b7;
}
.topics td b.warn {
  color: #fcd34d;
}
.topics td b.bad {
  color: #fca5a5;
}
.ttl-total {
  color: #54687a;
  font-size: 9px;
}
.empty-row {
  text-align: center;
  color: var(--dim);
  padding: 14px 4px;
}
.name {
  color: #93a8bc;
  word-break: break-all;
  line-height: 1.35;
}
.topic-name {
  color: #a8bccd;
}
.type {
  display: block;
  margin-left: 9px;
  font-size: 9px;
  line-height: 1.3;
  color: #4a5d6f;
  word-break: break-all;
}
.live-dot {
  display: inline-block;
  width: 5px;
  height: 5px;
  margin-right: 4px;
  border-radius: 50%;
  background: #33475a;
  vertical-align: middle;
}
.live-dot.on {
  background: var(--ok);
}
.live-dot.on.warn {
  background: var(--warn);
}
.live-dot.stale {
  background: #7f2d2d;
}

.note {
  margin: 0;
  font-size: 10px;
  color: var(--dim);
  line-height: 1.5;
  flex: none;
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
  padding: 2px 0;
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
  padding: 12px 4px;
  font-size: 11px;
}

.muted-row {
  display: flex;
  align-items: center;
  gap: 4px;
  flex-wrap: wrap;
  flex: none;
  padding-top: 5px;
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

.meta {
  font-size: 10px;
  color: var(--dim);
  flex-wrap: wrap;
}
.mono {
  color: #7dd3fc;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.pause {
  display: flex;
  align-items: center;
  gap: 3px;
  margin-left: auto;
}
.raw {
  flex: 1;
  min-height: 0;
  overflow: auto;
  margin: 0;
  padding: 8px;
  border-radius: 6px;
  background: #080e15;
  border: 1px solid var(--line);
  font-size: 10.5px;
  line-height: 1.5;
  color: #a8c0d4;
  white-space: pre-wrap;
  word-break: break-all;
}

.tf-warn {
  flex: none;
  padding: 5px 7px;
  border: 1px solid rgba(251, 191, 36, 0.35);
  border-radius: 5px;
  background: rgba(251, 191, 36, 0.08);
  color: #fcd34d;
  font-size: 10px;
}
.tf-pose {
  flex: none;
  display: flex;
  flex-wrap: wrap;
  gap: 4px 8px;
  font-size: 10px;
  color: #9fb4c7;
  padding: 5px 0;
  border-bottom: 1px solid rgba(30, 42, 56, 0.5);
}
.tf-tree-box {
  flex: none;
  max-height: 190px;
  overflow: auto;
  padding: 5px 6px;
  border: 1px solid rgba(30, 42, 56, 0.75);
  border-radius: 5px;
  background: #0a121a;
}
.tf-tree-head {
  color: var(--dim);
  font-size: 9px;
  margin-bottom: 3px;
}
.tf-tree-row {
  display: flex;
  align-items: center;
  gap: 4px;
  padding: 2px 3px;
  border-radius: 3px;
  font-size: 10px;
  color: #b9cedf;
  cursor: pointer;
  white-space: nowrap;
}
.tf-tree-row:hover {
  background: rgba(56, 189, 248, 0.08);
}
.tf-tree-row.selected {
  background: rgba(56, 189, 248, 0.16);
  color: #e2f3ff;
}
.tf-branch {
  color: #4f6b82;
  flex: none;
}
.tf-node {
  overflow: hidden;
  text-overflow: ellipsis;
}
.tf-tree-row .tf-tag {
  margin-left: auto;
}
.tf-list {
  flex: 1;
  min-height: 0;
  overflow: auto;
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.tf-row.selected {
  border-color: rgba(56, 189, 248, 0.55);
  background: rgba(56, 189, 248, 0.08);
}
.tf-row {
  flex: none;
  padding: 5px 6px;
  border: 1px solid rgba(30, 42, 56, 0.7);
  border-radius: 5px;
  background: #0b141d;
  font-size: 10px;
}
.tf-head {
  display: flex;
  align-items: center;
  gap: 4px;
  color: #cfe4f5;
}
.tf-child {
  color: #7dd3fc;
  font-weight: 600;
}
.tf-parent {
  color: #9fb4c7;
}
.tf-head .dim {
  color: #54687a;
}
.tf-tag {
  margin-left: auto;
  padding: 0 4px;
  border-radius: 3px;
  background: rgba(56, 189, 248, 0.12);
  color: #7dd3fc;
  font-size: 8.5px;
  text-transform: uppercase;
}
.tf-tag.stat {
  background: rgba(148, 163, 184, 0.16);
  color: #cbd5e1;
}
.tf-age {
  color: #6b8ba6;
  font-variant-numeric: tabular-nums;
  font-size: 9px;
}
.tf-val {
  color: #8fa7bb;
  font-size: 9.5px;
  line-height: 1.45;
  word-break: break-all;
}
</style>
