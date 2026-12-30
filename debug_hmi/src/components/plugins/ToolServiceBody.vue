<template>
  <div class="tool-body">
    <div class="tool-row">
      <select v-model="serviceName" class="tool-select tool-grow" @change="onServiceChange">
        <option v-for="s in SERVICE_OPTIONS" :key="s.name" :value="s.name">{{ s.name }}</option>
      </select>
      <button class="btn small" :disabled="serviceBusy || state.status !== 'open'" @click="callGenericService">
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
    <div class="tool-row">
      <button class="btn tiny" @click="fillServiceTemplate">填充示例</button>
      <button class="btn tiny" :disabled="!serviceResult" @click="copyServiceResult">复制结果</button>
    </div>
    <pre v-if="serviceResult" class="tool-diag service-result-pre">{{ serviceResult }}</pre>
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
        <span class="tool-mono">{{ h.time }}</span>
        <span class="svc-name">{{ h.name }}</span>
        <span class="svc-state">{{ h.ok ? '成功' : '失败' }}</span>
      </button>
    </div>
    <p class="tool-note">仅调用 bridge 白名单服务；执行前会显示 JSON 并二次确认。</p>
  </div>
</template>

<script setup lang="ts">
import { ref } from 'vue'
import { callService, pushLog, state } from '../../ros/app'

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
  { name: '/start_task', template: '{}' },
  { name: '/finish_task', template: '{}' },
  { name: '/nav/charge', template: '{\n  "request": ""\n}' },
  { name: '/task/list', template: '{\n  "request": ""\n}' },
  {
    name: '/task/start',
    template: '{\n  "request": "{\\"task_id\\":1,\\"map_name\\":\\"\\"}"\n}',
  },
  { name: '/device/manual', template: '{\n  "request": "{\\"mode\\":0}"\n}' },
]

const serviceName = ref(SERVICE_OPTIONS[0].name)
const serviceArgsText = ref(SERVICE_OPTIONS[0].template)
const serviceResult = ref('')
const serviceBusy = ref(false)
const serviceHistory = ref<ServiceHistoryItem[]>([])
let serviceHistorySeq = 1

function templateForService(name: string): string {
  if (
    name === '/stop_map_operation' ||
    name === '/switch_map' ||
    name === '/localization/switch_map' ||
    name === '/relocation'
  ) {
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
</script>

<style scoped>
.service-args {
  width: 100%;
  resize: vertical;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 10.5px;
  line-height: 1.45;
}
.service-result-pre {
  max-height: 140px;
}
.svc-history {
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.svc-history-title {
  font-size: 9.5px;
  color: #5f7488;
}
.svc-history-row {
  display: flex;
  align-items: center;
  gap: 6px;
  width: 100%;
  padding: 3px 5px;
  border: 1px solid #1b2a39;
  border-radius: 4px;
  background: #0c151f;
  color: #9fb4c7;
  font-size: 9.5px;
  text-align: left;
  cursor: pointer;
}
.svc-history-row:hover {
  border-color: #34506a;
}
.svc-name {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}
.svc-state {
  color: #7e91a4;
}
.svc-history-row.ok .svc-state {
  color: #6ee7b7;
}
.svc-history-row.bad .svc-state {
  color: #fca5a5;
}
</style>
