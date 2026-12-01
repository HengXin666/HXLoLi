# 改造存量 hx skill: 不可以顺手做的改动

- **`hx-archify`**: 上游 tt-a1i/archify 的 vendored 副本, 根目录 `layout.json` 已声明 vendored. 本仓不改它的文本与模块形态: 改了每次上游同步都会变成三方合并, 要改就改上游发布物. 声明的写法见 `references/code-quality.md` 的 "三种声明" 一节
- **站点工具在 `HXLoLi/scripts/notes/`**: hxid, tag, 标点和文风 lint 被 `HXLoLi/scripts/quality-gate.mjs`, 提交钩子 `HXLoLi/scripts/notes/hooks/pre-commit-note.sh` 和多个 skill 的 md 按具体路径调用. 搬动或改名必须在同一次改动里改全部调用方
- **`hx-anime-karaoke-ass` 在 `HXLoLi-Music` 里**: 改动前先看那个仓的 `git status`, 确认不与在途改动冲突
