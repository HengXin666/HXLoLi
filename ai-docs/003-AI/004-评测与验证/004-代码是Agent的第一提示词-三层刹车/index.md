---
hxid: "hx-364324c0"
title: "代码是 Agent 的第一提示词: 三层刹车和软件工厂"
created_at: "2026-11-30"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["AI Agent", "代码审查", "测试", "软件工厂"]
mdx:
  format: mdx
---

# 代码是 Agent 的第一提示词: 三层刹车和软件工厂

<Lead why="Agent 让写代码变快了, PR 却堆成山. CI 全绿, 合进去照样是一堆烂代码" claim="代码库本身就是 Agent 最大的提示词. 质量靠三层刹车: 自动检查, 自动评审, 人工评审, 而人工评审的每条意见都要沉到前两层" use="给自己的 Agent 流程装刹车: 哪些写成 lint, 哪些交给评审 Agent, 人只看什么, 工厂怎么从一个触发器开始" />

来源是 Matt Pocock 在 React Advanced 2026 (伦敦) 的演讲 [Why Software Fundamentals Still Matter](https://www.youtube.com/watch?v=n_5EDfJ6-uA) (B 站搬运 [BV1gP4n6LEdF](https://www.bilibili.com/video/BV1gP4n6LEdF/), 含问答)

演讲里提到的 skill 都在 [mattpocock/skills](https://github.com/mattpocock/skills/tree/9d775f407fb793553675fbe2c12749c89263825d) 提交 `9d775f4`

用到的有 tdd, codebase-design, improve-codebase-architecture, code-review, retro, 还有仍在测试的 software-factory

术语定义取自他的 [AI Coding Dictionary](https://github.com/mattpocock/dictionary-of-ai-coding)

术语定义取自他的 [AI Coding Dictionary](https://github.com/mattpocock/dictionary-of-ai-coding)

## 代码不便宜, 它是 Agent 的环境

人人都在说 "代码很便宜". Matt 说便宜的只是产出, 维护从来不便宜. 更要紧的是, 代码是 Agent 干活的环境, <Red>代码库就是 Agent 的第一提示词</Red>

健康的代码库把 Agent 限制在少数几条路上, 设计空间小, 产出就好. 烂代码库是一份很长的坏提示词, Agent 读到什么就学什么. 而 Agent 能按预算横向扩展, 所以代码库的好坏会被放大

他的 skills 仓库 README 说得更直白: Agent 把写代码提速了, 也把软件熵提速了. 解法是一个 "激进的新思路": 在乎代码的设计

## 先学刹车, 再踩油门

AI 带来了 "软件工厂" 的说法. Matt 把它分成两部分

- **油门**: 让工厂自己开工的东西. bug 报告, 需求, 工单一进来就自动派给 Agent, 不用人去开会话
- **刹车**: 让工厂慢下来, 提高产出质量的东西

学开车先学刹车. 只有油门, 就是一门烂代码大炮 (slop cannon). 刹车反而让你更快, 因为人工评审是现在的瓶颈, 送到人面前的东西越干净, 过得越快

<Flow caption="三层刹车, 越往后越贵" steps={[ { name: "自动检查: lint, 类型, 测试, 花的是 CPU", tone: "ok" }, { name: "自动评审: 子 Agent 按编码规范看 diff", tone: "ok" }, { name: "人工评审: 瓶颈, 要压到最少", tone: "bad" } ]} />

词典里三层的分界很清楚. 自动检查是确定性的, 只有通过和不通过, 不做判断. 自动评审是一个 Agent 审另一个 Agent, 会形成判断, 所以不确定. 人工评审是人读 diff, <Gold>读 Agent 对改动的描述不算评审</Gold>

## 第一层: 把 lint 拉满, Agent 需要摩擦

以前写 lint 规则有一种社交上的克制. Matt 早年给老板喜欢的写法写过一条自定义规则, 老板每次提交都被拦, 问他是不是故意的

Agent 没有这个问题. 它从摩擦里受益, 每多一条规则, 能走的路就少一条. 检查花的是 CPU 不是 token, 所以可以一层层叠上去

他现在用 Oxlint, React Doctor, React compiler 的规则, 还在写自定义规则

检查能让 Agent 自己纠错: 改代码, 跑检查, 报错连着文件和行号回到上下文, 再改, 不用人插手. 前提是确定性. 词典的说法是, <Red>会抖的测试是坏掉的检查, 不是另一种检查</Red>

但 lint 和类型只看源码. 测试才真的运行代码, 而测试是最容易说谎的一层. CI 绿了不等于能合

## 三种会说谎的测试

Matt 列的三种都是他自己的 Agent 写出来的真实测试

- **同义反复**: 测试只是把实现再写一遍. 代码里 `POST_CHARACTER_LIMIT = 280`, 测试就断言它等于 280. 改个名就要改测试, 却什么都没证明
- **对结构敏感**: 没装 React Testing Library, Agent 就把源文件读成字符串, 断言两个按钮在源码里的先后顺序. 把按钮抽成常量, 测试就挂
- **不可能失败**: 测 `useAudioBoost` 时把 AudioContext 整个 stub 掉. 浏览器对它的那套限制全被跳过, 线上一定会撞上, 测试永远绿

他给了一句能直接用的提示词, 让 Agent 扫一遍测试库

```text
Explore my test suite and identify tests or groups of tests that are
tautological, too structure sensitive, or whether mocks don't match reality.
```

tdd skill 把这些写成了反模式, 判据更锋利. 同义反复的修法是: 期望值必须来自独立的出处, 一个已知正确的字面量, 一个算好的例子, 或者 spec. 和实现用同一种方法算出来的期望值, 天然通过

对实现耦合的判据是: 行为没变, 一重构测试就挂. 还有一种是横向切片: 先把所有测试写完再写实现. 测的是想象中的行为, 修法是一次一个测试, 一次一段实现, 每个测试是一颗曳光弹 (tracer bullet)

tdd 还有两条规矩. 测试只写在事先和用户确认过的接缝 (seam) 上, 每个接缝附一句它能抓什么, 抓不到什么. 重构不在 red 到 green 的循环里, 它属于评审阶段

## 深模块让测试没法作弊

三种坏测试的病根在代码形状. Agent 写的模块常常把所有函数和常量都导出, 测试想碰哪里就碰哪里, 于是写出对结构敏感的测试

Ousterhout 讲深模块: 一个很小的接口后面藏大量实现, 例如 `JSON.parse`. 模块深了, 测试只能从小接口进去, <Gold>想测实现细节也够不着</Gold>

<Compare caption="同样的功能, 两种形状" left={{ title: "浅模块: 全部导出", items: ["每个函数, 常量都能被测试碰到", "测试跟着结构走, 一重构就挂", "Agent 默认写成这样"] }} right={{ title: "深模块: 小接口", items: ["测试只能从接口进", "实现随便改, 测试不动", "要主动重构出来"] }} />

codebase-design skill 把这套词定死了, 要求原样使用, 不许换成 component, service, API, boundary

- **接口 (interface)**: 调用方要正确使用它必须知道的一切. 不只是类型签名, 还有不变量, 顺序约束, 错误模式, 必需的配置, 性能特征
- **深度 (depth)**: 接口处的杠杆, 调用方每学一点接口能用到多少行为. 它明确拒绝了 Ousterhout 的 "实现行数比接口行数", 因为那会奖励往实现里注水
- **接缝 (seam)**: 取自 Feathers, 不改这里也能改变行为的位置, 接口就住在接缝上. 接缝放哪是一个单独的设计决定
- **杠杆和局部性**: 深度给调用方带来杠杆, 给维护者带来局部性: 改动, bug, 知识都集中在一处, 修一次处处修好

还有三条可以直接拿来判断的原则

- **删除测试**: 想象删掉这个模块. 复杂度消失了, 它只是一层转发. 复杂度在 N 个调用方那里冒出来, 它在干活
- **接口就是测试面**: 调用方和测试过同一个接缝. 你想越过接口去测, 多半是模块形状错了
- **一个适配器是假设的接缝, 两个才是真的**: 没有东西在接缝两边变化, 就别引入接缝

React 里对应的是状态. 状态散在一层层组件里, Agent 很难追. 收进 reducer 或状态机, 得到局部性: 状态只在一个文件里, 是纯函数, 不开浏览器就能测. 他做过 XState 核心团队, 对这一点很有感触

improve-codebase-architecture 专门找可以加深的地方

它先看 git 历史找热点, 只在最近常改的地方下功夫 (YAGNI), 再派一个新窗口的子 Agent 去逛代码库, 记下哪里理解一个概念要在很多小模块间跳

结果是一份 HTML 报告, 每个候选有前后对比图和强度标记 (Strong, Worth exploring, Speculative). 用户挑一个, 再进 grilling 把新接口问清楚

被否掉的理由值得留下, 就写成 ADR, 免得下次又被提出来

## 第二层: 编码规范交给评审, 不交给实现

大多数人把编码规范写进 AGENTS.md, 让写代码的 Agent 一边写一边守. Matt 说这是错的

<Figure src={require('./fig-load.svg').default} alt="实现 Agent 要探索, 实现, 调试, 编码规范被挤掉; 评审 Agent 只拿 diff 和编码规范" caption="同一份规范, 放在压力最小的那个 Agent 手里才会被认真执行" />

实现的 Agent 已经超载: 探索代码, 写实现, 修红掉的检查. 评审的 Agent 拿到的只是一份 diff, 不用探索, 不用写, 不用调试. 规范放进 `CODING_STANDARDS.md`, 只给评审读. 实现只管让它跑起来, 评审负责让它变好

词典补了另一半理由: 让写代码的 Agent 审自己, 几乎没用. 产生 bug 的会话里也装着产生 bug 的推理, 它会把自己的结论读成确认. <Red>新窗口的评审像陌生人一样看 diff, 评审要的就是这个</Red>

code-review skill 是这样做的

- **两个轴**: Standards (合不合本仓库写下来的规范) 和 Spec (做的是不是工单要的). 各派一个新窗口的子 Agent 并行跑
- **不混排**: 两份报告分开呈现, 不合并, 不跨轴排序. 守了全部规范但做错了东西, 和做对了东西但破坏了约定, 是两种失败, 一个轴不能掩盖另一个
- **坏味道基线**: 规范没写的地方, 用 Fowler 的 12 种代码坏味道兜底. 只当判断题, 而且仓库自己的规范永远优先, 工具已经管的不再报
- **先失败**: 对比的起点先用 `git rev-parse` 验证, diff 不能为空. 坏的引用要在这里失败, 不要在两个子 Agent 里失败

还有一条: 别外包给通用的 AI 评审工具. 自动评审的价值在于拦住你见过 Agent 一犯再犯的错, 规则要从你自己的项目里长出来

## 第三层: 同一句意见不写第二遍

人工评审不只是看代码, 也是在看产出代码的那套系统. 同一条意见写第二遍, 说明它该被沉下去

retro skill 做的就是这件事. 它回看一次会话, 按七类找改进: 导航, 自动检查, 编码规范, 全局 AGENTS.md, 工具开销, 无效指令, 信息获取. 每类附一句 "什么时候看这一类"

关键在分类. <Gold>机械的违规一律做成确定性检查</Gold>, 自定义 lint, pre-commit 钩子, 或 CI 任务, 选最便宜的那个. 默认是建检查而不是写规则

CODING_STANDARDS.md 只留真正要判断的, 比如 "和周围风格一致"

retro 对 AGENTS.md 的态度很严: 它每次会话都进上下文, 应该极度节制, 通常只放导航指针. 一个仓库连 pre-commit 和 CI 都没有, 这本身就是一条发现

这里懂行的人还有一个杠杆: 引导词. 规范写成一大段话, Agent 不一定照做; 换成行话, 一个词顶一段

<Compare caption="同一条规范, 一段话和一个词" left={{ title: "一大段描述", items: ["用户点赞时不等服务器, 先把数字改了 ...", "长列表滚动很慢 ...", "一个小部件报错, 整页不该白屏 ..."] }} right={{ title: "引导词", items: ["点赞, 关注, 收藏用乐观更新", "长列表做虚拟化", "每个仪表盘小部件包一层错误边界"] }} />

Agent 会在思考里复述 "错误边界" 这样的词, 行为就跟着走. 所以他说懂 React 比以前更值钱: 你的词汇量直接变成更紧的编码规范. 也可以让 Agent 翻一遍团队过往的 PR 评论, 改写成检查和规范

## 软件工厂: 从一个触发器开始

演讲只讲了刹车. 他仓库里还在测试的 [software-factory](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/in-progress/software-factory/SKILL.md) skill 把油门那一半也写出来了, 先是一套词

- **任务 (task)**: 工厂执行的一类工作, 定义一次跑很多次: 评审, 探索, 实现, 棘轮
- **触发 (trigger)**: 开始一次运行的事件, 工单变化, git 变化, 定时器, 或另一次运行
- **运行 (run)**: 一次任务在一台 runner 上从触发到结束. <Red>运行从不等人</Red>, 它结束, 人后来的改动再触发新的运行
- **runner**: 一次性的机器. 运行之间唯一的记忆是工单系统, git 和编排器

<Flow caption="一条最常见的链: 每个运行结束时触发下一个" steps={[ { name: "探索: 核对工单, 能复现就复现, 分类", tone: "ok" }, { name: "实现: 做到检查全过, 开 draft PR", tone: "ok" }, { name: "自动评审: 对照规范和工单", tone: "ok" }, { name: "返工: 只修评审点名的, 几次不过就交给人", tone: "bad" } ]} />

它的建议是慢慢开: 一次只加一个自动触发器, 先节流 (十个 bug 报告里只接一个, 定时器一天一次), 每个 PR 都要人看. 刹车赢得信任再放开油门, 每个循环都设几次上限再交给人

几个例子任务很值得抄

- **棘轮 (ratchet)**: 开了一条更严的 lint, 不过的文件进例外名单. 每天取一个修好开 PR. 名单清空迁移就完成, 检查只会越来越严
- **架构**: 每晚扫最近的改动, 把重构候选写成一张工单, 不触发任何东西, 等人挑
- **retro**: 每十个合并的 PR 抽一个, 读它的工单, 评审和日志, 给工厂自己的指令提 PR

每个任务都要答五个问题: 什么触发它, 它读写哪些服务, 它接着触发什么, 人在哪里重新介入, 什么阻止两次运行做同一件事

词典还给了一个反例: 没有任何人读代码的区域叫暗工厂 (dark factory). 出问题时没人知道改了什么, 每个改动都过了检查. Agent 无人值守地跑但 PR 有人看, 不算暗工厂

## 放到我的仓库里看

<Apply tiers={["写在 AGENTS.md", "交给评审", "自动检查"]} items={[ { path: "AGENTS.md", now: "hx-lessons 把用户纠正提炼成规则, 写进每次会话都加载的 AGENTS.md", next: "按 retro 的分法过一遍: 有自查判据的机械规则改成检查, 要判断的移进评审读的规范", from: 0, to: 2, label: "纠正写进 AGENTS", target: "机械的变检查" }, { path: "components/HX-AI-Review", now: "已有通用 AI CR 方案", next: "补一份只给评审读的编码规范, 来源是自己见过 Agent 反复犯的错; 拆成 Standards 和 Spec 两轴", from: 0, to: 1, label: "规范还在实现侧", target: "规范交给评审" }, { path: ".agents/skills/hx-tdd", now: "已有 TDD skill", next: "加上三种坏测试的判据和 '期望值要有独立出处', 或做成 HX-AI-Review 的一条规则", from: 1, to: 2, label: "坏测试没人查", target: "评审查三种坏测试" } ]} />

hx-lessons 的规则自带 "自查" 一行, 比如 "正文事件无 \fad/\alpha 渐隐", 这类本来就是机械判据, 是最适合改成检查的那一批

留在 AGENTS.md 里, 每次会话都在花上下文, 而且实现 Agent 未必顾得上

## 什么时候不成立

<Boundary items={[ "现场问答 (单向门和双向门, retro, 新人怎么练基本功) 没有拿到原文, 本文只用了他 skill 仓库里对应的写法", "三种坏测试都是他自己项目里的例子, 没有统计各占多少", "深模块不是越深越好: 接口一大, 测试从接口进也一样难写", "评审 Agent 也会漏. 能写成 lint 的规则, 不要只放在规范里", "software-factory 还在 in-progress, 词和例子以后可能会改" ]} />

## 留着查

术语定义在词典的 [Automated check](https://github.com/mattpocock/dictionary-of-ai-coding/blob/main/dictionary/Automated%20check.md), [Automated review](https://github.com/mattpocock/dictionary-of-ai-coding/blob/main/dictionary/Automated%20review.md), [Human review](https://github.com/mattpocock/dictionary-of-ai-coding/blob/main/dictionary/Human%20review.md), [Software factory](https://github.com/mattpocock/dictionary-of-ai-coding/blob/main/dictionary/Software%20factory.md)

工厂的全部例子任务在 [EXAMPLE-TASKS.md](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/in-progress/software-factory/EXAMPLE-TASKS.md). 这些 skill 怎么串成一次完整的开发, 见 [Matt Pocock 的 skill 流程笔记](../../007-Skill/004-Matt-Pocock的skill流程笔记/index.md "hxid:hx-cca538ad")
