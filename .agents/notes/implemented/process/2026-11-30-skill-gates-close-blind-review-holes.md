# Agent Note: skill 门禁补上盲审找到的判定漏洞

Status: implemented

Decision-ID: skill-gates-close-blind-review-holes

## Code

- `.agents/skills/hx-make-skill/scripts/checks.py`

## Problem

2026-11-30 对 hx-make-skill 的几轮盲审用夹具复现了一组门禁漏洞: 规则写在 SKILL.md 里, 门禁却放行违反它的 skill, 或者门禁自己违反规则

- 文本门禁在判 P1 与 P2 前把粗体内容换成 `x`, 粗体里的全角标点永远查不到, `--fix` 却会改它, 判和修对不上
- 文本门禁把所有 4 空格缩进行当缩进代码跳过, 用 4 空格缩进的嵌套列表项 P1 到 P6 都不查
- 文本门禁把 `**术语**:` 开头的行整行当成不检查的行, 句末标点 (P3) 和折行 (P4) 都不查
- 文本门禁的 P1 只认 9 个全角字符, `、` `《》` `‘’` `……` `——` 都能通过, prose-rules.md 却写 "除 `。` 外全部禁用"
- `--fix` 合并段落时会删掉行首行尾的标点 (`Done.` 变 `Done`), prose-rules.md 却写 "从不删字"; 它还把 `![a](b.png)` 改成 `! [a](b.png)`, `--check` 对每张图片误报 P2
- 冻结目录的判定会越过传入的根目录往上找, 多传一个无关目录就改变结果
- 校验器不查指向不存在文件的指针; 后来只查 SKILL.md, references 文件里的悬空指针照样通过
- 校验器只遍历 `references/` `scripts/` `assets/`, `steps/` `shared/` `entries/` 不查; 子目录里只要有一个文件被指到, 其余文件就都算过
- 指针检查用子串匹配并且看围栏代码: `references/b.md.bak` 算指到 `references/b.md`, 只在代码块里出现的路径也算有指针; 路径正则的 `\w` 吃进中文, `references/a.md的第一节` 被报成不存在
- 用户触发的 description 写成一长串触发词也通过; 模型触发的 description 缺触发词在 `--strict` 下也只是 WARN; `在用户提到 X 时使用` 被误报缺触发词
- 读 `agents/openai.yaml` 的正则会匹配被注释掉的行, 且只取第一个匹配
- 无 PyYAML 时的 frontmatter 回落比 YAML 更松: 不截行尾注释, 接受没闭合的引号和闭合引号后的多余文本
- 体量门禁对任何目录都豁免数据后缀; C4 不数 Python docstring, 也不认 `r"""` 前缀; `.lua` 的 `--` 注释不算, Python 里以 `*` 开头的续行却算注释
- 注释规则 (文件头最多一行, 不写 Markdown, 不写历史与日期) 只写在文档里, 没有门禁
- reference 词数用空白切分, 中文几乎不会触发 10k 词提示; 提示在 SKILL.md 已写 grep 时也照报, 永远消不掉

## Decision

- `prose_core.py`: P1 与 P2 用只遮标识符的视图, 粗体照查; 行尾判定仍用遮掉粗体的视图. 缩进行在列表里时按嵌套项处理. `**术语**:` 开头的行按正文检查, 但像列表项一样自己起一块. P1 禁用全部全角与 CJK 标点, 只允许 `。` `「` `」`, 这是用户 2026-11-30 定的规则; 有明确英文对应的才给 `--fix` 转写, 其余只报. 图片的 `![` 遮掉, 不判 P2
- `prose_rules.py`: `--fix` 合并段落时不删任何标点, P3 与 P5 留给人改, 结束时打印剩余处数. 冻结目录只在 path 与传入根之间找. 显式传入非 `.md` 文件退出码 2
- `checks.py`: `check_dangling` 扫 SKILL.md 与 `assets/` 以外的每个 L3 `.md`, 路径相对 skill 根或文件所在目录都算; `assets/` 是产出模板, 里面的路径属于它生成的项目; 跟在 `/` 后面的路径与本 skill 没有的顶层目录跳过. 指针检查覆盖六个目录, 只看围栏外, 不看反例行, 按完整路径匹配; 路径正则只认 ASCII. 用户触发的 description 含触发词或多于一句, 模型触发的缺触发词, 都用 `soft()`. reference 大小提示在 SKILL.md 同一行写了 grep 时不报
- `frontmatter.py`: 有 PyYAML 时用它读 `openai.yaml`, 回落路径丢掉注释行并取最后一个匹配; frontmatter 回落要求引号闭合. 指针视图 (去围栏, 去反例) 与完整路径匹配也放在这里, 供 `checks.py` 复用
- `check_layout.py`: C1 只豁免 `assets/` 下的数据后缀. 注释前缀按语言区分 (`.lua` 用 `--`, `*` 只对 `.ts` `.tsx`), docstring 认 `r` `b` `u` `f` 前缀. 新增 C5: 文件头注释超过一行, 注释里的 Markdown 粗体或链接, 注释里的 `YYYY-MM-DD` 都报错; Agent Note 路径是红线要求的反向引用, 不算日期
- hx-make-skill 自己的脚本: 文件头一行, 理由留在 note 里. 反向引用按红线每条决策每个目录一处, 其余 docstring 只说函数做什么

## Alternatives considered

- **什么都不做**: 最强理由是现有 hx skill 都已全绿, 漏洞只在夹具里出现. 否决: 全绿正是靠这些漏洞得来的, 门禁对自己的规则说谎, 用户就没法信 "三道门禁退出码 0"
- **复用现有方案, 只在 references 里把这些写成例外**: 最强理由是改文档零风险, 不会让别的 skill 变红. 否决: 悬空指针, 未指向的步骤文件和注释掉的开关都是功能缺陷, 写成例外等于承认规则不成立
- **悬空检查对所有路径一律报**: 否决: 别的 skill 的路径和仓库脚本路径会被误报, 实测 hx-tdd 的 `scripts/quality/coverage.json` 指的是目标项目
- **围栏代码里的路径也算指针**: 第一轮的做法, 理由是第五步的命令块本身就指到了门禁脚本. 改掉: 命令块里的路径没有 "这是什么, 什么时候读" 的描述, 悬空检查又不看围栏, 两条检查对同一行给出相反的判断. 门禁脚本改为在 SKILL.md 的脚本索引里逐个写明
- **`--fix` 继续删行尾标点, 改文档说明它会删**: 否决: 用户要求修复从不删字, 删掉的句号会改变语义, 而 `--check` 已经能把这些位置报出来
- **定义行整行跳过 P4, 只查 P3**: 否决: 盲审找到的两处恰好都是折行

## Consequences

- 门禁对盲审夹具全部报错: 悬空指针 (含 references 文件里的), 未指向的 `steps/1-a/index.md`, 只在代码块里出现的路径, `a.md.bak` 冒充 `a.md`, 注释掉的 openai.yaml 开关, 粗体与嵌套列表里的全角逗号, `、` `《》` `『』`, 3 行文件头与注释里的 Markdown 和日期, `r"""` docstring
- `--strict` 下 hx-tdd 与 hx-project-cover 由通过变为失败, 修法是把指向别处的路径写成带前缀的路径
- 已经全绿的 skill 可能因 P1 范围扩大和 C5 变红, 需要逐个修. 各 skill 的前后状态记录在当次改动的报告里, 不写进本 note
