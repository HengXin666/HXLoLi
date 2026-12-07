# 严禁

禁止主动启动博客程序, 永远只能用户启动

# 提交

PR 标题和提交标题写成 `[类型(范围)]: 描述`, 不超过 72 个字符 (squash 追加的 ` (#123)` 不算). 类型以 `.github/commit-convention.yml` 为准

- ai-docs 下的笔记: `[ai-docs]: 新增笔记本涨价的供应链视角笔记`. 不要写成 `[docs(ai-docs)]` 或 `[docs] ai-docs: ...`
- 其它文档: `[docs]: ...`; 代码: `[feat(music)]: ...`, `[fix(ci)]: ...` 这类

<!-- agent-notes:start -->
## Agent Notes 红线

改声明前先读其顶部多行注释引用的 `.agents/notes/...md`. 每条决策只保留一篇 note, `## Code` 逐行列仓库相对精确文件路径, 每个直接父目录只选一个代表文件, 在该文件的声明顶部反向引用该 note. 禁止 glob, 花括号和文件头占位引用

代码或 note 改动必须在同一 diff 配对, 同目录兄弟代码也算该决策的代码端. 单边改动必须 review, 不可用无关 note 或豁免文本放行. 过时事实就地改写, 废弃 note 直接删除并修复所有引用. `## Alternatives considered` 必须包含什么都不做 / 复用现有, 每项先给最强理由再否决

完成改动运行 `uv run scripts/redlines/agent_notes.py --diff`, 全量调研用 `--all`, 提交前用 `--staged`. AST 必须支持 cpp/ts/tsx/js/mjs/go/py/rs, 缺依赖或解析失败即失败. 规则见 `.agents/notes/AGENTS.md`

受保护的非 AST 资源改动报告 resource-review, 由人工核对决策和引用

CI 工作流始终容错完成, 有问题时在对应代码片段评论并保存完整 JSON 诊断. CI 成功只表示流程完成, 双链是否有效以诊断内容为准. 本地校验仍用非零退出码暴露问题
<!-- agent-notes:end -->
