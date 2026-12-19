# 文档约定

1. **所有图一律用 Mermaid**（`flowchart` / `sequenceDiagram` / `stateDiagram-v2` / `gantt` 等），
   不写 ASCII art、不贴外部图片。
   - 架构/数据流 → `flowchart`
   - 时序/状态迁移 → `sequenceDiagram`
   - 状态机 → `stateDiagram-v2`
2. 图里节点标题用中文 + 模块名（例如 `配准<br/>matcher`），便于对照代码。
3. 参数表用 Markdown 表格，标出**单位**与**默认值**。
4. 结论必须能被日志/指标复现：写数字，不写“差不多”“明显”。
5. 目录约定（顶层 6 类）：
   - 设计规格放 `docs/superpowers/specs/YYYY-MM-DD-<topic>-design.md`，实施计划放 `docs/superpowers/plans/`；
   - 当前方案总纲放 `docs/architecture/`；可执行运维手册放 `docs/runbooks/`；
   - 技术主题汇总放 `docs/dev/`（mapping/localization/navigation/ros1），图表放 `docs/dev/artifacts/`；
     原始详细调查文档归档在 `docs/archive/details/`；
   - 学习资料放 `docs/learn/`；
   - 交接快照放 `docs/archive/handover/`；被取代的方案/实验放 `docs/archive/`。
