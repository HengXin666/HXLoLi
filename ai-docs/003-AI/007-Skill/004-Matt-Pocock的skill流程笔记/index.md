---
hxid: "hx-cca538ad"
title: "Matt Pocock 的 skill 流程笔记: 从想法到上线"
created_at: "2026-11-30"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["AI Agent", "Skill", "工作流", "上下文工程"]
mdx:
  format: mdx
---

# Matt Pocock 的 skill 流程笔记: 从想法到上线

<Lead why="skill 装了一堆, 却不知道一个功能从想法到合并该按什么顺序用, 每一步之间上下文该怎么处理" claim="一个阶段一个窗口, 每个阶段留下一份产物 (词表, ADR, spec, 工单, 提交), 下一阶段靠指针去读它. 换阶段时按固定顺序决定继续, 清空, 交接, 派子 Agent 还是压缩" use="照着这条链跑一个真实功能, 并知道 hx 自己的 skill 在链上缺哪几环" />

来源是 [mattpocock/skills](https://github.com/mattpocock/skills/tree/9d775f407fb793553675fbe2c12749c89263825d) 提交 `9d775f4` 的路由 skill [ask-matt](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/engineering/ask-matt/SKILL.md) 和它指向的各个 skill

三个视频里零散提到的 grill-with-docs, to-spec, code-review, retro 都在这条链上

## 一个阶段一个窗口, 产物当指针

先记住一件事: 每个 skill 只负责一个阶段, 结束时留下一份写在磁盘上的产物. 下一个阶段不靠记忆接上, 靠<Red>读上一阶段的产物</Red>

这样做是为了两件事. 一是每个阶段只看见自己, Agent 不会因为看得见终点而赶工. 二是上下文窗口有一个好用的区间, 词典叫 smart zone, 前沿模型大约 125K 到 150K token 之后会变笨

阶段切开, 每段都能用最清醒的那部分

<Flow caption="主流程, 每一步的产物就是下一步的输入" steps={[ { name: "grill-with-docs: 对齐, 产出词表和 ADR", tone: "ok" }, { name: "to-spec: 产出 spec", tone: "ok" }, { name: "to-tickets: 产出带阻塞关系的工单", tone: "ok" }, { name: "implement: tdd 写, code-review 收尾, 提交", tone: "good" }, { name: "retro: 把教训沉进环境", tone: "good" } ]} />

## 第零步: 每个仓库先跑一次 setup

工单要发到哪? 分诊用什么标签? 词表放哪? 不先定下来, to-tickets 不知道该调 `gh issue create` 还是写一个本地文件

setup-matt-pocock-skills 每个仓库跑一次

它先自己查 (git remote, 已有的 AGENTS.md, GLOSSARY.md, `docs/adr/`, `.scratch/`), 再一节一节问, 每节先给推荐答案

确认后写进 `docs/agents/` 下的三份文件, 并在 AGENTS.md 加一个 Agent skills 小节指过去

- **issue tracker**: GitHub, GitLab, 本地 markdown (`.scratch/<功能>/`), 或你用一段话描述的其他系统
- **分诊标签**: 五个角色 needs-triage, needs-info, ready-for-agent, ready-for-human, wontfix, 默认标签名就等于角色名
- **领域文档**: 默认单一上下文, 根目录一份 GLOSSARY.md 加 `docs/adr/`. 只有发现 monorepo 信号才问要不要多上下文

只有离了配置就会出错的 skill 才写 "先跑 setup" 这一句 (to-spec, to-tickets, triage). tdd 这类没有配置只是不够锋利的, 不写, 这是 ADR 0001 的规定

## 对齐: 被追问到想清楚

最常见的失败是没对齐: 你以为它懂了, 做出来才发现完全不是. Matt 的修法是 grilling, 让 Agent 反过来一轮轮问你

grilling 把问题看成一棵设计树, 每个决定下面挂着依赖它的决定. 能现在问而不用猜答案的那些叫前沿 (frontier). 每轮把整个前沿一次问完

- **格式**: 每个问题编号, 附推荐答案, 措辞让你回 "yes" 就能接受
- **事实和决定分开**: 事实 Agent 自己查, 派一个新窗口的子 Agent 去查, 不阻塞其他问题. 决定是你的, 一个个摆给你, 等你回答
- **完成条件**: 前沿为空, 每个分支都走过, 没有任何东西被默默假设. 你确认之前不准动手

v1.1 专门加了 "事实和决定分开" 这一条. 原来那句 "能从代码里查到的就去查", 在别的 skill 里跑时被读成了可以自己替人做决定

grill-with-docs 在 grilling 之外再调 domain-modeling, 一边问一边维护领域模型

- **对照词表**: 你用的词和 GLOSSARY.md 冲突, 当场指出. 词含糊 (account 到底是 Customer 还是 User), 当场给一个准确的词
- **对照代码**: 你说的和代码做的不一样, 当场摆出来
- **当场写**: 一个词定了就写进 GLOSSARY.md, 不攒着. 词表里不放任何实现细节
- **ADR 要三条都满足**: 难以撤销, 没有上下文会让人奇怪, 是真的在几个方案里做了取舍. 缺一条就不写

README 里的例子说明词表为什么值钱: "一个 section 里的 lesson 被变成真的 (在文件系统里给了位置) 时有个问题", 有了词表之后只要说 "materialization cascade 有问题"

## 聊不出答案的问题, 写一段一次性代码

有些问题聊不出来: 这个状态模型对不对, 这个界面该长什么样. 这时绕去 prototype

- **问逻辑**: 做一个能双击打开的 HTML, 有自由操作的按钮和分步演示, 把状态机推进到纸上想不清的情况
- **问界面**: 在同一个路由上做几个差别很大的版本, 用 URL 参数切换

原型不要测试, 不要持久化, 不要抽象, 每次操作后把完整状态打出来. 做完不删: 结论并进正式代码, 原型本身提交到 `prototype/<名字>` 分支, 在实现工单上留一个指向它的指针. 它是一手来源

原型在自己的目录里, 所以用 handoff 衔接: 先 handoff 出去, 新会话里做原型, 再 handoff 回来, 在原来的讨论里引用结论

## 规划: spec, 再拆成曳光弹工单

一个会话做得完的活, 跳过这一节, 直接 implement. 要跨多个会话的, 先写 spec

to-spec 的关键约束是<Gold>不再访谈, 只综合已经聊过的</Gold>. 它只确认一件事: 打算在哪些接缝上测, 越高越少越好, 理想是一个. spec 里有问题陈述, 方案, 很长的用户故事列表, 实现决定, 测试决定, 不做的事

spec 里不写具体文件路径和代码片段, 它们很快就过期. 例外是原型里得出的状态机, reducer, schema, 比文字更准, 可以截取决策相关的部分贴进去, 注明来自原型

to-tickets 再把它拆成工单, 每张是一颗曳光弹: 穿过每一层 (schema, API, UI, 测试) 的一条窄而完整的路, 能单独演示, 大小装得进一个新窗口. 能先做的重构放最前面

- **阻塞关系**: 每张工单写明哪些工单完成后它才能开始. 没有阻塞的就是前沿, 随时能拿
- **大范围机械改动例外**: 改一个列名, 一改就断几千处, 没法做成垂直切片. 用 expand-contract: 先加新形式不删旧的, 再按包或目录分批迁移, 每批一张工单
- **先给你过目**: 列出每张的标题, 阻塞, 交付什么, 问粒度对不对, 阻塞对不对, 要不要拆或合

发布时, 本地 tracker 是一张工单一个文件, 按依赖顺序编号. 真的 tracker 用它原生的阻塞关系. 所有工单默认打 ready-for-agent

## 实现: 一张工单一个新窗口

两种做法. 自己一张张驱动: 每张工单跑一次 implement, 之间 /clear. 工单是自包含的, 上一张的上下文用完就扔

implement 本身很短: 有工单号就先去拿, 在事先约定的接缝上用 tdd, 常跑类型检查和单个测试文件, 最后跑全量测试, 调 code-review, 提交到当前分支

想让它自己编排, 用 implement-spec. 它把工单当成任务图, 不当成步骤列表

<Flow caption="implement-spec: 永远在推前沿" steps={[ { name: "可选: 探索子 Agent 把笔记写到仓库外", tone: "ok" }, { name: "每张就绪工单一个实现子 Agent, 各自一个 worktree", tone: "good" }, { name: "合并子 Agent 并进集成分支, 前沿变了就再派", tone: "ok" }, { name: "全部完成后对集成分支跑一次 code-review", tone: "ok" } ]} />

子 Agent 之间的沟通要少, 主要靠上下文指针: 指向 spec, 工单, 调研笔记, 之前的提交. 已经能用指针拿到的信息不重复传

## 收尾: 两轴评审, PR, retro

code-review 对比一个固定起点的 diff, 分两轴: Standards (合不合规范) 和 Spec (做的是不是要的). 两个新窗口的子 Agent 并行跑, 报告分开呈现, 不跨轴排序

要发 PR 时, pr skill 写 PR 描述: 能说明改动的最小视觉材料, 前后对比的证据, 还有两个判断

- **门**: 单向门还是双向门. 能回滚的是双向门, 风险低; 有破坏性或难撤销的是单向门
- **爆炸半径**: 一个词概括影响范围, 比如布局偏移, 下游消费者会不会坏

最后是 retro, 在要回看的那个会话里跑, 清空之前. 它不改代码, 改环境: 导航指针, 自动检查, 编码规范, AGENTS.md, 工具. 机械的错误变成检查, 要判断的变成规范, 下一次构建从更好的起点开始

## 换阶段时: 按顺序问五个问题

上下文规矩: 对齐, spec, 工单这三步在同一个窗口里做完, 中间不压缩, 让它们建在同一份思考上. 之后每个 implement 从工单重新开始

阶段之间怎么处理是整张图里最模糊的决定. [PHASE-BOUNDARIES.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/engineering/ask-matt/PHASE-BOUNDARIES.md) 给了一棵树, 从上往下问, 第一个 "是" 胜出

<Fork from="一个阶段做完了" caption="按顺序问, 不要从压缩开始" options={[ { name: "能继续吗: 下一阶段要读这一阶段的原文, 或 smart zone 还够", tone: "good" }, { name: "上下文和下一步无关吗: /clear, 最便宜", tone: "ok" }, { name: "要交接吗: 换 harness, 换目录, 交给同事, 中途分出支线, 用 handoff", tone: "ok" }, { name: "能无人值守做完吗: 派子 Agent", tone: "ok" }, { name: "都不是: /compact, 带上一句下一阶段要做什么", tone: "last" } ]} />

继续排第一, 因为除了继续, 其他每个选项都把一手来源换成了二手来源: 会话原文变成一份摘要. 摘要信息有损, 噪声少, 余量大. 只有留下来的代价大于它省下的, 才值得付这份损失

<Red>压缩是默认, 不是第一反应</Red>. 从压缩开始的典型失败是: 新会话对一个被摘要压扁的决定充满自信, 而且是错的. 而清空的代价是单向的: 清掉了相关的上下文, 读 diff 也找不回 "为什么这样做"

阶段中间不做这个决定. 中途压缩会让 Agent 丢掉线索, 要么继续, 要么把剩下的活拆给子 Agent

## 三条匝道

不是所有工作都从一个想法开始. 三种情况会产生工作, 然后汇进主流程

- **bug 和需求堆着**: triage 用状态机推进 issue, 写出 Agent 能直接接手的简报, 交给 implement. 只处理别人提的, to-tickets 产出的工单已经就绪, 不再分诊. 发到 tracker 上的每条评论都要以 "由 AI 在分诊时生成" 开头
- **难查的 bug**: diagnosing-bugs. 先造一个在这个 bug 上会变红的紧反馈环, 再复现和最小化, 列 3 到 5 个可证伪的假设, 一次只改一个变量, 修之前先写回归测试. 修完在同一会话跑 retro
- **又大又雾的项目**: wayfinder. 把工作画成 tracker 上的一张地图, 子 issue 是决策工单, 一次解决一个, 只做决定不交付. 雾散了从 to-spec 汇入, 让 spec 把地图上的决定收拢

wayfinder 有几条很有意思的规矩. 地图第一件事是写下目的地, 它决定每张工单的形状. 地图是索引, 不存决定, 每个决定只住在它的工单里. 每张工单大小是一个 100K token 的会话

工单分四种: 调研 (AFK, 派子 Agent), 原型, grilling (都要人在场), 任务 (只为解锁某个决定而做的手工活). 要人在场的工单, Agent 永远不能替人答自己的问题

## 放到我的仓库里看

<Apply tiers={["没有", "有对应的 skill", "接进流程"]} items={[ { path: ".agents/skills/hx-note", now: "hx-note 的 align 步骤里有 grill, 但只服务笔记", next: "对代码工作抽出一个通用的 grilling, 事实派子 Agent 查, 决定一轮轮问", from: 1, to: 2, label: "对齐只在笔记里", target: "通用 grilling" }, { path: ".agents/skills/hx-tdd", now: "有 TDD skill", next: "加 '只在事先确认的接缝上测', 并让实现完调用代码评审", from: 1, to: 2, label: "tdd 单独用", target: "接进实现链" }, { path: "components/HX-AI-Review", now: "push 和 PR 时跑 AI review", next: "加 Spec 轴: 对照工单检查缺了什么, 多做了什么", from: 1, to: 2, label: "只有一个轴", target: "Standards 加 Spec" }, { path: "AGENTS.md", now: "没有 spec, 工单拆分和 retro 这几环", next: "先补 retro: 会话结束时把纠正分到检查和规范两边, 而不是都进 hx-lessons", from: 0, to: 1, label: "缺 retro", target: "会话后复盘" } ]} />

hx-agent-notes 的决策笔记和 ADR 是同一件事, 而且更严: 代码和笔记必须同一个 diff 配对. 这一环 hx 比 Matt 走得远, 不用照搬他的 ADR 格式

## 什么时候不成立

<Boundary items={[ "一个会话做得完的小改动: 直接 implement, 走全套是浪费", "没有 issue tracker 也没有 GitHub: 用本地 markdown 也能跑, 但 implement-spec 的并行和原生阻塞关系会弱很多", "smart zone 约 125K 到 150K 是词典里的经验值, 而且标了有争议, 换模型会变", "wayfinder, software-factory 一类还在变, 本文按提交 9d775f4 的写法记录", "这些 skill 默认 GitHub 和 Claude Code, 别的 harness 的问答工具和子 Agent 行为要自己核对" ]} />

## 留着查

完整路由在 [ask-matt](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/engineering/ask-matt/SKILL.md), 每个 skill 给人看的说明在仓库的 [docs/](https://github.com/mattpocock/skills/tree/9d775f407fb793553675fbe2c12749c89263825d/docs) 下, 发布在 aihero.dev/skills-名字

这条链上用到的写法 (用户触发编排, 模型触发装纪律, 藏起后续步骤) 见 [好 skill 四查](../003-好skill四查-触发结构引导剪枝/index.md "hxid:hx-5ae875f1"). 三层刹车和软件工厂见 [代码是 Agent 的第一提示词](../../004-评测与验证/004-代码是Agent的第一提示词-三层刹车/index.md "hxid:hx-364324c0"). 从哪个仓库启动这些会话见 [Home Repo 模式](../../../004-工具链/003-Home-Repo模式-让Agent从一个仓库出发/index.md "hxid:hx-887024ac")
