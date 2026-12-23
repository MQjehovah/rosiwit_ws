// 浏览器构建中替代 Node 的 fs 模块。
// protobufjs 的 Node 兼容代码会探测 fs.readFile/readFileSync；
// 这里提供空实现，避免 Vite 输出 "Module fs has been externalized" 警告。
const fs = {
  readFile: undefined,
  readFileSync: undefined,
}

export const readFile = undefined
export const readFileSync = undefined
export default fs
