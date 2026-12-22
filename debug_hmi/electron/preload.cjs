const { contextBridge, ipcRenderer } = require('electron')

contextBridge.exposeInMainWorld('hmiDesktop', {
  isDesktop: true,
  platform: process.platform,
  versions: {
    electron: process.versions.electron,
    chrome: process.versions.chrome,
    node: process.versions.node,
  },
  getSystemStats: () => ipcRenderer.invoke('hmi:system-stats'),
})
