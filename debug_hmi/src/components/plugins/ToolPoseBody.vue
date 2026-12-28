<template>
  <div class="tool-body">
    <div class="tool-row">
      <button
        class="btn"
        :class="{ primary: active }"
        :disabled="startDisabled"
        @click="toggle"
      >
        {{ active ? '取消标注' : '地图标注' }}
      </button>
      <span class="tool-meta">{{ active ? '点击地图标注位置，拖动调整朝向，松开确认' : '选择后在地图上点选标注' }}</span>
    </div>

    <div v-if="active && state.pendingPose" class="tool-box">
      <span class="tool-meta">当前标注</span>
      <span class="tool-mono">
        x {{ state.pendingPose.x.toFixed(2) }} · y {{ state.pendingPose.y.toFixed(2) }} · yaw
        {{ ((state.pendingPose.theta * 180) / Math.PI).toFixed(1) }}°
      </span>
    </div>

    <div v-if="tool === 'relocate'" class="tool-meta">
      目标地图：{{ state.slam.map_name || '当前无地图' }}
      <span v-if="tool === 'relocate' && !state.slam.map_name" class="warn-text">（需要先有地图名 map_name）</span>
    </div>

    <p class="tool-note">{{ note }}</p>
  </div>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { cancelPoseTool, startPoseTool, state } from '../../ros/app'
import type { PoseTool } from '../../ros/poseTool'

const props = defineProps<{ tool: PoseTool }>()

const active = computed(() => state.estimating && state.poseTool === props.tool)
const startDisabled = computed(
  () => state.status !== 'open' || (props.tool === 'relocate' && !state.slam.map_name),
)
const note = computed(() => {
  if (props.tool === 'initialpose') {
    return '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才发布 /initialpose 话题。'
  }
  if (props.tool === 'relocate') {
    return '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才调用 /relocation 服务。'
  }
  return '选择后在地图上点击位置并拖动朝向，松开鼠标弹出确认框，确认才下发导航目标点 /move_base_simple/goal。'
})

function toggle(): void {
  if (active.value) cancelPoseTool()
  else startPoseTool(props.tool)
}
</script>

<style scoped>
.warn-text {
  color: #fcd34d;
}
</style>
