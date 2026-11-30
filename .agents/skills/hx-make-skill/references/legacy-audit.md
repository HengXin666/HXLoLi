# 改造存量 hx skill: 不可以顺手做的改动

- **`hx-archify`**: 上游 tt-a1i/archify 的 vendored 副本, 根目录 `layout.json` 已声明 vendored. 本仓不改它的文本与模块形态: 改了每次上游同步都会变成三方合并, 要改就改上游发布物. 声明的写法见 `references/code-quality.md` 的 "三种声明" 一节
- **`hx-note/scripts` 被跨仓引用**: `HXLoLi/scripts/quality-gate.mjs`, `assets/pre-commit-note.sh` 和 skill 内的 md 都指向具体脚本路径. 重构必须在同一次改动里改全部调用方
- **`hx-anime-karaoke-ass` 在 `HXLoLi-Music` 里**: 改动前先看那个仓的 `git status`, 确认不与在途改动冲突
