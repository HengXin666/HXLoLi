---
hxid: "hx-5ae875f1"
title: "好 skill 四查: 触发, 结构, 引导, 剪枝 (对照 hx-make-skill)"
created_at: "2026-11-30"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["AI Agent", "Skill", "上下文工程", "提示词工程"]
mdx:
  format: mdx
---

# 好 skill 四查: 触发, 结构, 引导, 剪枝 (对照 hx-make-skill)

<Lead why="skill 越装越多, 却分不出好坏, 也拼不出它们承诺的效果" claim="每一句话都在花两种预算之一: Agent 的上下文, 或人的记性. 好 skill 选对触发方式, 只留每个分支都要的, 用一个词带动行为, 删掉不改变行为的句子" use="拿四查和他仓库里的真实改法过一遍 hx-make-skill, 知道哪些该改, 哪些是它比 Matt 强的地方" />

来源是 Matt Pocock 在 AI Engineer World's Fair 2026 的录播演讲 [The Missing Manual](https://www.youtube.com/watch?v=UNzCG3lw6O0) (20:43, B 站搬运 [BV1yuxg6TE74](https://www.bilibili.com/video/BV1yuxg6TE74/))

演讲之后他把清单写成了 skill [writing-for-agents](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/productivity/writing-for-agents/SKILL.md). 本文按 [mattpocock/skills](https://github.com/mattpocock/skills/tree/9d775f407fb793553675fbe2c12749c89263825d) 提交 `9d775f4` 写, 仓库里的 CHANGELOG, ADR 和每个 skill 的实际写法都算来源

## 每句话都在花两种预算

Matt 把问题叫 skill hell: 教程地狱, 框架地狱之后的第三种. skill 随手能装, 但没有一把尺子判断好坏, 装得越多越拼不起来

他给的尺子是四查: 触发, 结构, 引导, 剪枝. 背后是同一个账本, 先记住它

- **上下文负担 (context load)**: 常驻在 Agent 窗口里的东西, 每一轮都花 token 和注意力, 不管用不用得上
- **认知负担 (cognitive load)**: 落在人身上的. 你得记住有哪些文档, 什么时候该叫哪个. 人就是索引

<Red>把东西从一边挪走, 就是记到另一边</Red>. 认知负担不是越少越好, 它是人保留主导权的代价: 该人判断的地方花它, 不需要的地方省掉

writing-for-agents 开头就说, 它管的不只是 skill. AGENTS.md, 被指针指到的文档, spec, 工单, 运行时的提示词, 包装不同, 写法一样. 下面四查对这些都成立

## 一查触发: description 是一根常驻指针

模型触发的 skill, description 一直留在上下文里, Agent 读到它再决定要不要读 SKILL.md. 它是一根上下文指针 (context pointer): 指向窗口外的材料, 写着什么条件下该去读

朴素做法是全做成模型触发, 理由很充分: 模型能叫, 人也能叫, 两头都占

坏在两处. 一是 100 个模型触发的 skill, 每次请求都多 100 段 description. 二是指针不保证被跟随, 写得再贴切, Agent 也可能不读. 想确认它该触发时触发, 就得写评测

<Compare caption="两种都有代价, 只是记在不同的账上" left={{ title: "模型触发 (superpowers 的路线)", items: ["description 常驻, 每轮都花上下文", "Agent 可能不跟这根指针", "要写评测确认触发时机"] }} right={{ title: "用户触发 (Matt 的路线)", items: ["只有人敲名字才能叫到", "上下文里一个字都不占", "人要记住它存在"] }} />

他的判据写在 [SKILL-MECHANICS.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/productivity/writing-for-agents/SKILL-MECHANICS.md): 只有 Agent 必须自己找到它, 或别的 skill 要调用它, 才做成模型触发. 只会被人手动叫的, 一律用户触发

两种 description 的写法完全不同. 模型触发的写给 Agent 看, 带上触发的分支. 用户触发的写给人看, 一句摘要, 触发词全删

### 指针的措辞决定它可不可靠

writing-for-agents 说, 决定 Agent 什么时候去读的, 是指针的措辞, 不是背后的材料. 必须读的东西挂在一根措辞含糊的指针后面, 这是一个方差 bug

修法有顺序: <Gold>先把措辞改锋利, 改不好才把材料搬进正文</Gold>. 三条写法

- **引导词放最前面**: 指针就是靠这个词触发的
- **一个分支一个触发词**: 同一个分支的几个同义词只算一个, 合并掉
- **正文已经说了的身份信息删掉**: 常驻的每个字每轮都在付钱

### 两家 harness 要一致

他的仓库里, 用户触发要同时设两处: frontmatter 的 `disable-model-invocation: true`, 和 `agents/openai.yaml` 的 `policy.allow_implicit_invocation: false`. 一个 skill 要么两家都是用户触发, 要么两家都不是

这条是踩过坑的. v1.2.2 的 CHANGELOG 记了一次修复: writing-for-agents 本该是模型触发, `openai.yaml` 里却留着 `false`, Codex 把它从模型可见的列表里过滤掉了, 只有显式写 `$writing-for-agents` 才叫得到

### 谁能叫谁

仓库 README 把两种 skill 的分工说得很清楚: 用户触发的负责编排, 模型触发的装可复用的纪律. 用户触发的可以调用模型触发的, 但永远不能调用另一个用户触发的

调用写成明确的工具调用: `Call the Skill tool with "grilling"`. 不写 `/grilling` 让模型自己领会, 也不写跨目录的 `../other-skill/FILE.md`. 他的说法是, 点名那个工具, 命中率比在正文里丢一个斜杠命令高

grill-me 全文就是这样: 7 行, 正文一句 "Call the Skill tool with grilling". 用户触发的外壳, 加一个模型触发的 grilling 装着真正的规则

用户触发的 skill 多到记不住时, 解法是一个路由 skill (他的叫 ask-matt), 不是把它们改成模型触发. 路由 skill 只能提示, 不能替人叫

## 二查结构: 步骤和参考, 按分支披露

一份 skill 只由两种东西组成: 步骤 (按顺序做什么) 和参考 (做的时候要查的定义, 规则, 模板). 可以全是步骤, 可以全是参考, 也可以混着. 先分清, 再决定每样东西放多高

writing-for-agents 把位置排成一个梯子, 按 Agent 多急着要: 文件内的步骤, 文件内的参考, 放到指针后面的参考. 推得太少顶层臃肿, 推得太多藏住了 Agent 真要的东西

判据是分支. to-spec 只有一个分支: 三步, 两份参考 (测试接缝是什么, spec 模板), 每次运行都要, 所以都留在 SKILL.md 里

domain-modeling 不一样. 它可能更新词表, 可能写 ADR, 也可能两样都不做. 每种情况是一个分支, 不同的运行走不同的路

<Figure src={require('./fig-branch.svg').default} alt="domain-modeling 的 SKILL.md 只放步骤和两根指针, 词表模板和 ADR 模板在外部文件" caption="每个分支都要的留在 SKILL.md, 只有部分分支要的放到指针后面" />

只有一个分支用的参考放进 SKILL.md, 就是让每次运行都替它付钱. 搬到同目录的文件里, SKILL.md 留一句 "要改词表时用 GLOSSARY-FORMAT.md 的格式"

这不只是省 token. writing-for-agents 的说法是: 有步骤的文档里塞了该披露的参考, <Red>步骤就被埋了, 照不照做变成抛硬币</Red>

拆完还有一条: 同一个概念的定义, 规则和例外放在同一个标题下, 不要散开. 读到一部分, 旁边的就一起读到了. 这和重复不同, 重复是一个意思写两遍, 散开是一个意思拆成几块

两个 skill 都要用的参考怎么办? 有一个是模型触发的, 就放在它里面, 另一个去调用它. 两个都是用户触发的, 谁也叫不到谁, 就放进 skill 体系外面的普通文件, 两边都用指针指过去

## 三查引导: 用一个词带动行为

最常见的抱怨是 "我写清楚了, 它就是不照做". Matt 认为多数时候是没用引导词 (leading words)

例子是 Agent 按层写代码: 给它一大块活, 它先写完全部数据库层, 再写全部 schema, 全部接口, 最后前端. 人会先打通一条细的再扩展

朴素做法是写一段话: 不要按层写, 先做一个小的能跑的切片. Agent 读了, 照样按层写

修法是换成 vertical slice 这个词, 在全文反复用它. 这个词在预训练里本来就有完整的含义, 一个词顶一段话

Agent 会在思考里复述它, <Red>思考轨迹里出现 "做一个薄的垂直切片", 就说明这个词起作用了</Red>. 没出现就换一个更强的

writing-for-agents 说引导词锚两次. 在正文里锚执行: 每次出现, Agent 都伸向同一种行为. 在指针里锚触发: 同一个词出现在你的提示, 文档和代码里, Agent 更容易把它和这份材料连起来

### 去找可以收成一个词的段落

他要你主动去找: 三个地方都在展开同一组形容词, 一根指针花一句话比划一个概念, 都是在等一个词

- "快, 确定, 开销低" 收成 _tight_ (一个 tight 的反馈环)
- "一个你信得过的循环" 收成 _red_. 模糊的门槛变成能观察的二值状态: 这个循环在这个 bug 上变红了, 或者没有

自造的词也行, 但它在预训练里什么都没有, 你得花定义的 token 换. 先找现成的

仓库里的实例: diagnosing-bugs 第一阶段的完成条件就是 tight 和 red 两个词, 要求你给出一条已经跑过一次的命令, 能在这个 bug 上变红, 结果确定, 几秒内跑完, 不用人参与

还有 tdd. v1.1 把它的逐步 Workflow 整段删了, 理由是 red, green 这些词模型本来就懂, 逐步写出来是在复述. 同时引入 seam 作为 "测试写在哪" 的引导词: 只在事先和用户确认过的接缝上写测试

### 用禁止来引导会适得其反

"不要按层写" 里最显眼的就是 "按层". writing-for-agents 管这叫否定 (negation): 别想大象, 脑子里就只剩大象. 否定是个弱修饰, 被它修饰的概念更强, 禁令一半读成了指令

修法是写正面目标, 比如 "写一行注释", 被禁止的那个就不用说出口. 只有实在没法正面说的硬护栏才用禁止, 而且要配上正面目标

### 藏起后面的步骤, 换这一步的苦功

第二种不听话是做得太浅. 典型是 plan mode: 先问澄清问题, 再出计划. Matt 试过的每一种 plan mode, 问题都问不够

原因是 Agent 看得见终点. 它知道最后要交计划, 问两三个就急着写

writing-for-agents 管这叫过早完成 (premature completion): 后面看得见的步骤在拉它, 完成条件的清晰度在抵抗

<Flow caption="把一步拆成一个 skill, Agent 一次只看见一步" steps={[ { name: "grill-with-docs: 只管问, 看不见后面要写 spec", tone: "good" }, { name: "to-spec: 把讨论合成 spec", tone: "ok" }, { name: "to-tickets: 拆成垂直切片的工单", tone: "ok" } ]} />

但拆分是第二步. 第一步是把完成条件写好, 本地改, 很便宜. 好的完成条件有两个属性

- **清晰**: Agent 分得清做完没做完. "达成理解" 这种边界会诱发过早完成
- **苛刻**: 要求多少. "每个改过的模型都交代到了" 逼出的苦功, 远多于 "列一个改动清单"

最强的完成条件既能检查, 又要求穷尽. grilling 的就是: 当待问的前沿 (frontier) 为空, 决策树每个分支都走过, 没有任何东西被默默假设, 才算完. 而且用户确认之前不准动手

条件确实写不清, 又亲眼看到它在赶, 才拆. 拆也只有跨真正的上下文边界才有效 (换会话, 派子 Agent). 同一会话里内联调用下一个 skill, 后面的步骤还在窗口里, 等于没藏

## 四查剪枝: 重复, 沉积, 缓存, 无效指令

能用的 skill 还要最后过一遍删. 大 skill 往往不是病本身, 是下面几种病的症状

- **重复**: 一个意思写在两处. 每个意思只留一个出处, 改行为只改一处. 重复还会把一个意思的分量抬得比它该有的高
- **沉积 (sediment)**: 加东西感觉安全, 删东西感觉危险, 过时的层一层层沉下来, 最后要往下挖才找得到还活着的那部分
- **缓存**: 重述 `package.json`, 目录结构, `--help`. 环境本身就是出处, 抄过来只会过期. 只缓存查不到的: 没写下来的约定, 一个决定的理由, 配置不会告诉你的坑
- **无效指令 (no-op)**: 模型默认就会这样做, 写了也不改变行为

无效指令最难看出来, 因为它读起来很有用. 演讲的例子是 implement skill 里一整段 "提交信息要写详细". 删掉它, Agent 还是会写一条像样的提交信息

<Gold>删掉一句, 行为不变, 这一句就是白占上下文</Gold>. 不通过就删整句, 不要只删几个字. 这个判断相对于模型, 两个人有分歧, 是对模型默认行为有分歧, 靠跑文档解决, 不靠争

引导词也能是无效指令. "be thorough" 对一个本来就挺仔细的模型没用, 修法是换一个更强的词 (relentless), 不是换一种技巧

grilling 的 description 就用了 "Grill the user relentlessly"

最极端的例子是 wait-what: 三行. CHANGELOG 说它的机制就是名字本身, 讲简洁的 skill 失败的方式就是越写越长, 一份 400 行的 skill 照样让模型啰嗦

## 怎么知道写完了

writing-for-agents 的文档页给了几个能自己看出来的信号

- 文档越改越好, 也越改越短, 最后剩下的少得让你意外
- 你能指着一个引导词, 看到它在不止一个地方改变了 Agent 的行为
- 没有任何东西以任何形式说了两遍. <Red>重复是一份文档从没被测过的最可靠信号</Red>
- 只有一个分支要的参考, 在指针后面, 不在主文件里

没有自动评测. 检查靠手跑这份文档, 出了问题用上面这些失效模式的名字去诊断: 先说出是哪种病, 再治那种病

文档页的常见问题里还有三条很实用

- **让 Agent 替你写 skill?** 它会写得很啰嗦, 它不会自己做删除测试, 也不会自己找引导词. 用这份参考去审它的草稿
- **让 Agent "精简" 一份文档, 结果功能被删了?** 它优化的是长度, 因为长度是它看得见的. 删除测试查的是行为
- **skill 只在造它的那个任务上好用?** 做一遍再让 Agent 写成 skill, 会贴合那一次. 把那次运行留作证据, 再刻意泛化, 删掉只属于那个仓库的细节

## 仓库层面的几条规矩

除了单个 skill 怎么写, 他的仓库对 skill 之间的关系也有约定, 都写在 AGENTS.md, ADR 和 `.out-of-scope/` 里

- **硬依赖才写前置指针**: ADR 0001 规定, 没有配置就会出错的 skill 才写 "先跑 /setup-matt-pocock-skills"; 只是输出会不够锋利的, 用模糊的一句带过. 理由是别把指针当仪式到处抄
- **读和做分开**: 只是读 GLOSSARY.md 取词汇, 是一行指针; 主动去改领域模型, 才是调用 domain-modeling
- **派子 Agent 一律新窗口**: 有的 harness (比如 Codex) 默认会分叉父会话, 子 Agent 就继承了它本该逃开的上下文
- **不在 skill 里防递归**: 子 Agent 无限套娃是 harness 该管的. 写在 skill 里的防护只管这一个 skill, 每次都花 token, 还得看模型听不听
- **路由要跟着改**: 加, 改名, 删 skill 时必须同步 ask-matt. 他的说法是, 漏掉一个新 skill 或还指向一个旧 skill 的路由, 是在撒谎
- **能组合就不新建**: 行为能用现有 skill 拼出来, 就不加新 skill. 每个 skill 都是永久的维护面

## 拿四查过一遍 hx-make-skill

hx-make-skill 有 213 行 SKILL.md 和 5 份 references, 规范依据是 Anthropic 的公开标准. 它重在 "装得上, 被触发", Matt 重在 "每个字值不值"

下面按四查列差距, 再列它强过 Matt 的地方

**触发: 两家不一致.** frontmatter 写 `disable-model-invocation: true`, `agents/openai.yaml` 却是 `allow_implicit_invocation: true`. 在 Claude Code 和 DSH 里是用户触发, 在 Codex 里是模型触发, 正是 Matt 在 v1.2.2 修过的那类问题

**触发: description 写给了不读它的人.** 655 字符, 全是 "Use when ..." 触发词. 可它在用户触发下根本不进模型上下文, 而给人看又太长

**触发: 规则里没有 "先选触发方式".** 原则三说 "description 是唯一的触发机制", 只覆盖了模型触发

校验器对缺 "Use when" 一律报 WARN, 用户触发的 skill 照规矩写一句人话, 反而会被报

**结构: 一半是参考, 还有几份重复.** 预算表在 SKILL.md 和 spec-checklist.md 各一份

文本规范表在 SKILL.md 和 prose-rules.md 各一份, SKILL.md 自己还写着 "不要复制规则正文". 脚本清单列了两次

**结构: 只有一个分支用的参考没披露.** "常见失败" 和 "落地位置" 只在排障时用到. 步骤目录模板只在流程型 skill 用到. 它们每次都被读

**引导: 第一步没有完成条件.** "先问清楚" 列了三个问题, 没说问到什么程度算完, 后面五步又都看得见, 正是过早完成的配置. 它的 "一次只问一个问题并附推荐答案" 本身很好

**剪枝: 有沉积和缓存.** "当前只有 hx-make-skill 与 hx-note 清偿到 strict 全绿" 是会过期的状态. 脚本清单在重述 `--help`. 它自己也没过自己的门禁: `check_layout.py` 报 `scripts/prose_core.py` 301 行, 超了 300 行上限

<Compare caption="不是谁替代谁, 各有对方没有的东西" left={{ title: "hx-make-skill 欠的", items: ["触发方式两家不一致", "同一张表存两三份", "第一步没有完成条件", "状态句混进规则"] }} right={{ title: "hx-make-skill 强的", items: ["三条可执行门禁, 退出码说话", "forward-test 和去污染清单", "三家 loader 的静默失效差异", "description 含冒号会被整个丢掉"] }} />

右边是 Matt 没有的. 他明说没有自动评测, 靠手跑和删除测试. hx-make-skill 靠脚本兜底, 这一条不该丢. 更新方向: 补上四查的判断, 删掉重复和沉积, 让 SKILL.md 先过自己的标准

### 其他 hx skill 的触发一致性

按 Matt 的规矩扫了一遍 HXLoLis 和子仓里的 skill. 写了 `disable-model-invocation: true` 的有 8 个, 其中只有 hx-tdd 和 hx-agent-code 两个在 `openai.yaml` 里配了 `false`

hx-note, hx-ai-docs, hx-code-quality, hx-anime-karaoke-ass, hx-kfx 没有 `openai.yaml`, Codex 按默认允许隐式调用

hx-make-skill 有 `openai.yaml` 但写的是 `true`. 这 6 个在 Codex 里都不是用户触发

## 放到我的仓库里看

<Apply tiers={["文字约定", "写进 hx-make-skill", "校验器能查"]} items={[ { path: "HXLoLi/.agents/skills/hx-make-skill/SKILL.md", now: "触发规则只讲 description, 没有两种负担的取舍", next: "第三步先选用户触发还是模型触发, 用户触发的 description 写一句人话", from: 0, to: 1, label: "触发方式没得选", target: "先选触发方式" }, { path: "HXLoLi/.agents/skills/hx-make-skill/scripts/checks.py", now: "不查两家触发是否一致, 用户触发也要求 Use when", next: "加一条 frontmatter 与 openai.yaml 一致的检查; 用户触发时跳过 Use when", from: 0, to: 2, label: "两家触发不一致", target: "校验器查一致" }, { path: "HXLoLi/.agents/skills/hx-make-skill/references/spec-checklist.md", now: "预算表和文本规范表在 SKILL.md 里各有一份副本", next: "SKILL.md 只留指针, 表只在 references 里", from: 0, to: 1, label: "表存了两份", target: "只留一个出处" }, { path: "HXLoLi/.agents/skills/hx-make-skill/scripts/prose_core.py", now: "301 行, 自己的 check_layout 报错", next: "拆出词表常量到兄弟文件", from: 1, to: 2, label: "自己没过门禁", target: "门禁全绿" } ]} />

改动清单和改写稿放在 `ai-docs/.hx-staging/matt-pocock-2026-11/`, 清单是 `hx-make-skill.review.md`, 逐条标了依据. 哪些采纳由你定, 采纳的再落到 skill 里

## 什么时候不成立

<Boundary items={[ "引导词会在思考轨迹里复述, 是演讲里的观察, 没有给出数据", "no-op 是相对模型的: 换一个更弱的模型, 原来多余的句子可能又有用了", "全用用户触发的前提是人记得住. 团队里新人多, 认知负担会变成没人用, 这时要靠路由 skill 和文档页", "Matt 的仓库主要按 Claude Code 和 Codex 写, DSH 的触发开关要单独核对", "B 站搬运版 41 分钟, YouTube 原版 20:43. 本文按原版和仓库写, 搬运版多出的部分没核对" ]} />

## 留着查

完整清单是 writing-for-agents 的 [SKILL.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/productivity/writing-for-agents/SKILL.md) 和 [SKILL-MECHANICS.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/productivity/writing-for-agents/SKILL-MECHANICS.md). 给人看的那一面在 [docs/productivity/writing-for-agents.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/docs/productivity/writing-for-agents.md)

两种触发在两家 harness 的开关, 以及 "Call the Skill tool" 的写法, 在 [.agents/invocation.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/.agents/invocation.md)

每个 skill 都配一页给人看的文档, 模板在 [.agents/writing-docs.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/.agents/writing-docs.md), 用来减轻用户触发带来的认知负担

偏 Anthropic 规范的那一篇是 [Agent Skill 编写最佳实践](../002-Agent-Skill编写最佳实践/index.md "hxid:hx-753a9d1a"), 预算数字和 forward-test 在那里. 他的 skill 怎么串成一条流程, 见 [Matt Pocock 的 skill 流程笔记](../004-Matt-Pocock的skill流程笔记/index.md "hxid:hx-cca538ad")
