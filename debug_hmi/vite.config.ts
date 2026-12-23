import { fileURLToPath, URL } from 'node:url'
import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

// 前端只通过 WebSocket 访问 rosbridge，不需要任何反向代理。
// base: './' 让 dist 可以直接丢到任意静态目录（甚至 file:// 之外的本地 http 服务）。
export default defineConfig({
  base: './',
  plugins: [vue()],
  resolve: {
    alias: {
      // protobufjs 的 Node 分支 require("fs")，浏览器构建用空模块避免 Vite externalize 警告
      fs: fileURLToPath(new URL('./src/shims/fs.ts', import.meta.url)),
    },
  },
  server: {
    host: '0.0.0.0',
    port: 5173,
  },
  build: {
    target: 'es2020',
    chunkSizeWarningLimit: 1200,
  },
})
