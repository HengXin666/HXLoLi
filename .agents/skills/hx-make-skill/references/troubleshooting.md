# 排障: skill 不触发, 加载不了

## skill 不触发 / 加载不了

第一类是 "没被触发", 第二类是 "根本不存在", 第三类是 "一家行为正确另一家不对". **症状相近, 根因完全不同**, 排查时先分清. 三类都不报错, 所以靠校验器兜住

1. **(模型触发的 skill) 触发信息不在 description 里**: description 只写了 "做什么", 或者把 "什么时候用" 写进了 body 的 `## When to Use` 段. body 在触发前不可见, 模型没有依据加载它. 写法见 `references/patterns.md` 第一节
2. **frontmatter 解析失败, 整个 skill 被丢弃.** 典型原因: `description` 是裸标量却含 `: ` (如 `description: 工作台  协议化: 需要摸清链路`), YAML 把它当嵌套 mapping 报错. 现象: 调用时得到 `skill "<name>" is unknown or no longer available`, 而目录与正文都在, 别的 skill 照常可用. 修法: 值里只要有 `: ` 就给整个值加引号 (`description: "a: b"`) 或用折叠标量 `>-`. 各家失败后的行为见 `references/spec-checklist.md` 第 5 节
3. **frontmatter 与 `agents/openai.yaml` 的触发开关不一致**: 一家能叫到, 另一家叫不到或会隐式触发. `validate_skill.py` 会报

## 落地位置与扫描根

DSH 的优先级: 项目级扫描根最高, 用户级最低, `Config.customSkillDirs` 居中. DSH 另外接受单文件 `<name>.md`, 但按本仓规范 skill 一律写成目录

DSH, Claude Code, Codex 三家在扫描根, 嵌套发现, frontmatter 失败后的行为, 隐式调用开关上的差别见 `references/spec-checklist.md` 第 5 节
