---
hxid: "hx-887024ac"
title: "Home Repo 模式: 让所有 Agent 从同一个仓库出发"
created_at: "2026-11-30"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["AI Agent", "工作流", "多仓库"]
mdx:
  format: mdx
---

# Home Repo 模式: 让所有 Agent 从同一个仓库出发

<Lead why="项目一拆成几个仓库, skill 和 AGENTS.md 就开始到处复制, 副本悄悄分叉, 没人发现" claim="把共用的 skill, 规范, wiki 和工具收进一个 home repo. Agent 永远从这里启动, 别的仓库只是 AGENTS.md 里的一行上下文指针" use="给 HXLoLis 做策划时, 知道每样东西该搬进来还是留在子仓, 指针怎么写, 按什么顺序落地" />

来源是 Matt Pocock 的视频 [The Home Repo](https://www.youtube.com/watch?v=hWe-j78vNpc) (2026-11-12, 8:53, B 站搬运 [BV1BuWZ6REZ5](https://www.bilibili.com/video/BV1BuWZ6REZ5/))

补充来源有三份

- 配套文章 [The Home Repo Pattern](https://aihero.dev/the-home-repo-pattern), 里面有建 home repo 的提示词
- 他的 [AI Coding Dictionary](https://github.com/mattpocock/dictionary-of-ai-coding) 里 Home Repo, Context pointer, Progressive disclosure 三个词条
- [mattpocock/skills](https://github.com/mattpocock/skills/tree/9d775f407fb793553675fbe2c12749c89263825d) 提交 `9d775f4`

## Agent 在哪启动, 就只看得见哪里

先记住一件事: Agent 每次会话自动拿到的东西 (AGENTS.md, skill 的 description, settings) 全部来自启动目录. <Red>会话从哪开始, 决定 Agent 知道什么</Red>

只改一个仓库时这没问题. 改着改着要动另一个仓库也不难, Agent 本来就能跨目录干活, 一次会话出两个 PR

难的是每次会话都该带上的东西: skill, 编码规范, 词表, wiki. 它们放在哪, 你就得在哪启动. Home repo 的答案是把它们收进一个仓库, 然后永远在这里启动

<Figure src={require('./fig-home.svg').default} alt="home repo 里有 AGENTS.md, skills, settings, wiki, 自制 CLI, 会话在这里启动, 按路径连到其他仓库" caption="虚线就是 AGENTS.md 里的一行行路径. 代码还在原来的仓库, home 只放每次会话都要的东西" />

## 两种朴素做法都会烂掉

第一反应是把 skill 和 AGENTS.md 复制进每个仓库. 在哪启动都能用, 看起来很合理

问题出在第二次修改. code-review 的规则加一条, 三四十份副本都要改. 漏掉几份, 不同仓库的 Agent 就按不同版本的规则干活, 不报错, 没人发现

这不是假设. HXLoLis 里 hx-agent-notes 有五份副本, 其中 HXLoLi 那份已经和根目录分叉: SKILL.md 少了两段门禁报告规则, 还有 9 个其他文件内容不同. 另外三个子仓的副本和根目录一致

第二个反应是放进用户目录, 比如 `~/.claude/skills`. 只有一份, 哪里都读得到

<Compare caption="一个是副本太多, 一个是没人看见" left={{ title: "复制进每个仓库", items: ["30 到 40 份要手动同步", "漏改不报错, 副本悄悄分叉", "每个仓库的 Agent 规则不同"] }} right={{ title: "放进用户目录", items: ["藏在本机, 没人记得更新", "落后于团队的版本", "占了留给个人习惯的位置"] }} />

用户目录在 Matt 看来是过渡方案. 那里该放 "我自己怎么工作" 的偏好, 不是 "团队要求怎么工作" 的规则. 理想状态是所有人用同一套 skill, 而且它跟着项目一起进版本控制

## 什么进 home, 什么留在子仓

词典给了一条分界: 只关于一个仓库的东西留在那个仓库, 跨仓库都成立的东西进 home

<Compare caption="判据: 这条换个仓库还成立吗" left={{ title: "留在每个子仓", items: ["这个仓库的代码", "它自己的 AGENTS.md", "它的构建和测试命令", "只关于它的文档"] }} right={{ title: "收进 home repo", items: ["跨仓库用的 skill", "AGENTS.md, 每个仓库一个指针", "编码规范, 词表, 全局决策", "连外部服务的 CLI 和它的环境变量"] }} />

文章特别点了一句: <Gold>编码规范是第一份值得共享的文档</Gold>. 一套通用的规范在项目之间能直接迁移, 而它恰好是最容易被复制走样的那份

子仓保留它自己的历史, 远端和 issue. Home 不吞并代码, 只指向代码

## 指针是一行, 但要写对

Home 的 AGENTS.md (Claude Code 读 CLAUDE.md) 有一节 Other Repos, 一个仓库一行

每行就是一根上下文指针 (context pointer): 窗口里只占一行, 背后的仓库只有跟过去才花 token

```text
## Other Repos
Storefront (Next.js app): ~/repos/acme/storefront. Clone from git@github.com:acme/storefront.git if missing.
Payments API: ~/repos/acme/payments-api. Read its AGENTS.md before changing it.
AI Hero: ~/repos/ai/ai-hero (git pull to view latest, likely out of date)
```

词典说一根指针要两样东西: 稳定的路径, 和足够让 Agent 判断 "什么时候值得跟" 的描述. <Red>光写一个路径, Agent 没理由跟过去</Red>, 需要它的会话也会跳过

所以每行至少写清它是什么. 需要提示的仓库再加一句, 例如 "改它之前先读它的 AGENTS.md", 或者 "本地副本可能过期, 先 git pull". 提示写在指针里, 比把规则抄过来便宜

## 缺了就 clone, 并发就开 worktree

换一台新机器, 路径上没有这个仓库, Agent 按指针里的远端自己 clone. 已经在了就直接用. 也有人把子仓 clone 进 home 里面再 gitignore 掉, 效果一样

几个 Agent 同时改同一个仓库, 每个功能在那份 clone 里开一个 worktree. 每个仓库只 clone 一次, 几乎零配置. 代价是隔一阵要清一次 worktree

加一个仓库就是在 AGENTS.md 里加一行. submodule 也能做到同样的事, 文章的说法是 5 到 10 个仓库用 submodule 也行, 纯路径指针能做同样的事

## 设置和私有 skill 跟着 home 走

Matt 的 home 里, `.claude/skills` 放的是不打算公开的私有 skill, 因为对他的生意太敏感. 永远从这里启动, 所以每次会话都在

`settings.json` 也放进来. 它进了版本控制, 改一处, 整个团队下次启动就生效. 对团队来说, <Gold>home repo 本身就是要共享的那个东西</Gold>, 所有人都在它里面跑 Agent

这里有个前提别漏: home repo 应该是私有仓库. 私有 skill, 内部路径, 工具的环境变量都在里面

## 超过二十个仓库, 先分区再指

一个仓库一行, 二十个左右没问题. 到几百个, 指针多到 Agent 没法在里面挑. 修法是渐进披露 (progressive disclosure): 先按业务分区, 每区一个文件

```text
## Other Repos
Billing (invoices, payments, tax): see repos/billing.md
Storefront (web and mobile apps): see repos/storefront.md
Internal tools: see repos/internal.md
```

Agent 先选区, 再在那个文件里找仓库, 靠的只是普通的文件系统查找. 到几千个仓库, skill 的使用者多到该用 skill marketplace 分发了

## wiki 和工具会在 home 里长出来

Matt 说用了 home repo 之后, 他写工具的胆子大了很多. 只有一个地方会启动 Agent, 工具放这里就一定用得上

他的 home 叫 personal wiki, 里面是一份 Karpathy 式的 LLM wiki

旁边长出一个 `wiki` 命令行, 能查 Gmail, Slack, Discord, YouTube, GitHub, 日历, 还能开关 Cold Turkey 屏蔽

于是一条指令可以跨很多系统: 去 Discord 找到那条反馈, 到课程仓库里修掉, 再用课程管理器的 skill 改课程. <Red>home 连起来的不只是代码, 还有 Agent 能用的数据和工具</Red>

wiki 怎么维护, 他仓库里还在测试的 [chief-of-staff](https://github.com/mattpocock/skills/blob/9d775f407fb793553675fbe2c12749c89263825d/skills/in-progress/chief-of-staff/SKILL.md) skill 写得很具体

- **结构**: `index.md` 列出每一页和一句摘要; 其余每页只讲一件事, 一个决定, 一个反复出现的问题, 一个子系统
- **来源不搬进来**: issue, PR, 记录只引用, 不复制, 不改
- **三个动作**: 学到东西就更新所有相关页 (ingest); 做决定前先读索引 (query); 定期找矛盾和孤页 (lint)
- **写历史, 不写现在**: 每条带日期, 关于代码的带提交号. 变了就加一条新的, 把旧的标成过期

最后一条很关键. wiki 跟不上代码, 所以它从不声称 "现在是这样", 只记录 "某天在某个提交上是这样"

## 不是 monorepo 的替代品, 是退路

Matt 很喜欢 monorepo, 他在 Vercel 做过 Turborepo 的布道. 能合成一个仓库就合

<Compare caption="能合就合, 合不了才用 home repo" left={{ title: "Monorepo", items: ["所有东西天然在一起", "公有和私有仓库没法混", "要全团队同意迁移"] }} right={{ title: "Home repo", items: ["子仓各自保留历史, 远端, issue", "公有私有随便混", "只多一个仓库, 不用谁同意"] }} />

在软件工厂里也一样用: 把 home repo 放进跑 Agent 的沙箱, 它按指针 clone 需要的仓库. 工厂本身的代码也可以住在 home 里

## 照着做的策划顺序

文章附了一段建 home repo 的提示词. 它的工作方式值得照抄: 事实 Agent 自己查, 只把决定交给人, 而且在你批准计划之前只读不写, `.env` 这类机密文件不读

决定是一轮一轮问的. 每个问题编号, 附推荐答案, 措辞让你回一个 "yes" 就能接受. 依赖还没定的问题的问题, 留到下一轮

<Flow caption="四步, 第三步批准之前不改任何文件" steps={[ { name: "盘点仓库: 路径, 远端, 公私, 最后提交", tone: "ok" }, { name: "盘点共享物, 每样只进一个桶", tone: "ok" }, { name: "出去向表和 AGENTS.md, 等人批准", tone: "good" }, { name: "建 home, 在子仓新分支上删掉搬走的副本", tone: "ok" } ]} />

第一轮要问四件事: 哪些仓库进指针 (推荐最近有提交的), home 放哪 (推荐在其他仓库旁边新建私有仓库), 个人用还是团队共享, harness 启动时读 AGENTS.md 还是 CLAUDE.md

第二步的四个桶

- **shared**: 跨仓都成立, 搬进 home
- **duplicate**: 同一份在多处. 先 diff, 标出最新的, 只搬那一份
- **repo-specific**: 只关于一个仓库的代码, 命令或领域, 留在原地
- **installed**: 从公开 skill 库或 marketplace 装的, 保持安装

第四步做完要逐行报告: 每一项的结果, 在每个子仓建了哪些分支, 跳过了什么和理由. 推不推送, 由人决定

## 放到我的仓库里看

HXLoLis 已经是半个 home repo: 根目录本身是 git 仓库, 用 submodule 挂着十个子仓, `.agents/skills` 放着共用的 skill

而且它公私混合 (HXLoLi-imouto 必须是私有仓库), 正好是 monorepo 合不了的情况

<Apply tiers={["散在各仓", "收进 HXLoLis", "从 HXLoLis 启动"]} items={[ { path: "AGENTS.md", now: "90 行全是规则, 没有一行指向子仓", next: "加 Other Repos 一节, 每个子仓一行: 是什么, 路径, 远端, 先读它的 AGENTS.md", from: 0, to: 2, label: "没有仓库指针", target: "每个子仓一行路径" }, { path: "HXLoLi/.agents/skills/hx-agent-notes", now: "五份副本, HXLoLi 这份已和根目录分叉", next: "先 diff 定出最新版, 根目录留一份, 子仓的删掉或改成指向根目录", from: 0, to: 1, label: "五份 hx-agent-notes", target: "只留根目录一份" }, { path: "HXLoLi/.agents/skills/hx-make-skill", now: "根目录和 HXLoLi 各一份, 目前一致", next: "删掉 HXLoLi 这份, hx-ai-docs 里的路径改指根目录", from: 0, to: 1, label: "两份 hx-make-skill", target: "只留根目录一份" }, { path: "AGENTS.md", now: "hx-lessons 里的字幕特效和站点 UI 规则在根目录, 每次会话都加载", next: "分别下沉到 HXLoLi-Music 和 HXLoLi 的 AGENTS.md, 根目录只留指针", from: 1, to: 2, label: "子仓规则在根目录", target: "下沉到对应子仓" } ]} />

还有一个入口问题: 现在 hxoa 映射给 Agent 的根是 HXLoLi 子仓, 会话从子仓开始, 根目录的 skill 和 AGENTS.md 都看不见

按 home repo 的用法, 应该映射 HXLoLis, 让 Agent 顺着指针进 HXLoLi

子仓会被单独 clone 的地方 (CI, 别人只拉一个仓库) 要单独想. hx-agent-notes 的红线门禁在子仓 CI 里跑, 删副本之前先确认 CI 拿得到根目录那份

## 什么时候不成立

<Boundary items={[ "只有一个仓库: 直接把 skill 放在仓库里, 不用多一层", "子仓会被单独 clone (CI, 协作者): 看不到 home 里的 skill. 要么 CI 也先拉 home, 要么必需的规则留在子仓", "指针不保证被跟随. 必须先读的东西要在指针里写清什么时候读, 只写路径会被跳过", "二十个左右, 几百个, 几千个这几个规模分界都是经验值, 没有测量", "worktree 越开越多, 要定期清理, 否则磁盘和分支都会乱" ]} />

## 留着查

HXLoLis 的 Other Repos 草稿, 按 .gitmodules 和各仓 README 写成. 是否加 "先读 AGENTS.md" 这类提示, 要看每个子仓有没有自己的 AGENTS.md

```text
## Other Repos
HXLoLi (Docusaurus 博客, 笔记, ai-docs): ./HXLoLi. Clone from https://github.com/HengXin666/HXLoLi.git if missing. Read its AGENTS.md first.
HXLoLi-Music (音频, 歌词, 字体, ASS 特效): ./HXLoLi-Music. Clone from https://github.com/HengXin666/HXLoLi-Music.git if missing.
HXLoLi-ANiMe (番剧数据): ./HXLoLi-ANiMe. Clone from https://github.com/HengXin666/HXLoLi-ANiMe.git if missing.
HXLoLi-imouto (私有内容, 部署时加密): ./HXLoLi-imouto. Private. Never copy its content into public repos.
HX-UI (React 组件库): ./components/HX-UI. Clone from https://github.com/HengXin666/HX-UI.git if missing.
HX-AI-Review (push 和 PR 时的 AI review): ./components/HX-AI-Review. Clone from https://github.com/HengXin666/HX-AI-Review.git if missing.
HX-Memory (跨项目 Agent 记忆层): ./components/HX-Memory. Clone from https://github.com/HengXin666/HX-Memory.git if missing.
HX-Workflows: ./components/HX-Workflows. Clone from https://github.com/HengXin666/HX-Workflows.git if missing.
HXLoLi-NaGaMe (隐藏内容): ./components/HXLoLi-NaGaMe. Clone from https://github.com/HengXin666/HXLoLi-NaGaMe.git if missing.
HX-DataLock (加密 SDK): ./utils/HX-DataLock. Clone from https://github.com/HengXin666/HX-DataLock.git if missing.
```

建 home repo 的完整提示词在 [The Home Repo Pattern](https://aihero.dev/the-home-repo-pattern) 的 Set one up 一节, 可以直接粘进一个在 HXLoLis 启动的新会话. 同一系列的 skill 写法见 [好 skill 四查](../../003-AI/007-Skill/003-好skill四查-触发结构引导剪枝/index.md "hxid:hx-5ae875f1")
