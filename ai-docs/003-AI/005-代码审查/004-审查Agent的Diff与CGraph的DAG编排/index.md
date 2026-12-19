---
hxid: "hx-99445a95"
title: "审查 Agent 的 Diff 怎么喂给模型, CGraph 的 DAG 怎么调度"
created_at: "2026-12-19"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["上下文工程", "C++"]
mdx:
  format: mdx
---

# 审查 Agent 的 Diff 怎么喂给模型, CGraph 的 DAG 怎么调度

<Hook scene="一场 C++ 社区线上大会的录播里, 第一个 talk 讲自建的 AI 代码审查 Agent. 它发的建议块偶尔错一行, 一点合并就删掉了函数名; 试点后用户问得最多的是: 能不能回复 AI 的评注" question="模型读得懂 diff, 评注为什么会放错行? 人回了话, 下一轮怎么才能不越审越多?" answer={<>两个问题一个解法: 每轮由代码把 diff 渲染成一页, 行号写死, 讨论串挂在原处; 模型只填一张表. </>} lead="同场的 CGraph 是一个 C++ DAG 调度框架, 走的是同一个思路:" />

<Takeaway label="一句话">审查 Agent 像给模型现做一个 GitHub 的 Files changed 页: 行号, 讨论串, 新旧改动都画好; CGraph 像先跑一遍静态分析再执行的编译器</Takeaway>

各节的结论先列在这里

- 一条线: 代码画页面并核对, 模型只填表, 人做的事进下一轮的页面
- 审查范围: 补丁整页推给模型, 补丁外的代码用只读工具展开; 不 checkout 整个仓库
- diff 渲染: 行号由代码写进每一行, 模型只读数, 不数行
- 评论锚点: 只收页面上出现过的行号和讨论串 id, 发之前代码核一遍
- 上下文接续: 每轮相对 PR base 重画一整页, 约 2 倍 diff, 不缓存不压缩
- 上下文准确性与工具: 行号和叠加靠渲染, 3 行上下文靠工具; 工具只读, 不给 shell
- 收敛: 人的回复和 resolve 都在页面里, 不限新意见也会走到 approve; 规则我建议写进代码
- CGraph 编排: 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务
- CGraph 调度: init 时标好形状, 纯串行退化成一个循环
- 其余省流: Mooncake 的跨机 KV cache 池, cinatra 的几处小改动

![审查 Agent 的一轮: 四个点各在哪, 怎么接到下一轮 ##w600##](./overview.drawio.svg)

来源是 B 站录播 [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/), 四个 talk. CGraph 的实现另外对过源码, 固定在提交 [0f3eb78](https://github.com/ChunelFeng/CGraph/tree/0f3eb7821a9b06ee1d5f25d3445eb13114d84455)

## 代码画页面并核对, 模型只填表, 人做的事进下一轮

<Takeaway>能算出来的结构不留给模型推. 模型的输入是一页渲染好的文本, 输出是一张表; 取数, 渲染, 核对, 发布都是普通代码</Takeaway>

四个点是一条线上的四步, 前一步给后一步打底

- diff 渲染让每行都有现成的行号, 锚点才有 "页面上有没有" 可核
- 核过的评注挂在真实的行上, 下一轮才找得回它们, 原位插回页面
- 讨论串插回原处, 模型才读得到人改了什么, 回了什么, 才谈得上收敛

一轮的输入和输出都是数据, 同一个 PR 可以反复重跑, 换提示词, 换模型. <Gold>模型从不直接调 GitHub, 它只填一张表</Gold>

<Fold title="细节: 一轮里哪些步骤有副作用" meta="5 条">

- 取数 (有副作用): PR 的 target 和 head, unified diff, 以前每次审查的 review id 和看过的 head, 全部讨论串
- 渲染 (纯函数): 首轮画行号写死的 diff; 再审画新旧 hunk 和讨论串
- 状态机: 模型读页面, 用只读工具补看补丁外的代码 (缺的 import 一类), 不给 shell; 最后进结束状态, 交出一张表
- 核对 (纯函数) 和发布 (有副作用): 表里的锚点过一遍, 再由服务代码发成一个 review
- 记账: 存下这次的 review id 和 head sha, 下一轮靠它找锚点. 讲者用 LangGraph 一类工作流加 Langfuse 记每一步的入参和产出

</Fold>

## 审查范围: 补丁整页推进去, 补丁外的代码用工具展开

<Takeaway>只给补丁会缺上下文, checkout 整个仓库又管不住预算. 讲者学人在 GitHub 上看 PR: 看补丁, 需要时点开折叠处</Takeaway>

![审查范围的三条路: 只给补丁, checkout 整个仓库, 补丁加展开工具 ##w600##](./fig-scope.drawio.svg)

他讲了什么

- 只给补丁: 熟悉代码库的人光看补丁就能审不少 PR, GitHub 页面上展示的也是补丁. 补丁小, 上下文可控
- 但补丁自带的前后 3 行不够. 典型症状他叫 Missing import: import 和 include 在文件开头, 没改; 模型没看到整个文件, 就报缺 import
- checkout 整个仓库: Claude Code 一类通用 agent 就这么做, 自己调命令看 diff. 代码全一些, 他说 "也没那么全"
- 代价是预算爆炸: 工具调用的限制得完全放开, 否则连 agent 有没有把补丁从头看到尾都不知道
- 他的取法是补丁加工具. GitHub 上两个 hunk 之间是折叠的, 按展开按钮看剩下的代码; 这个按钮就相当于一个工具
- 建议块也不走 checkout: 让 agent 改文件再 git diff, 行号能算准; 但它可能改到补丁外的文件, 就得自动开 PR, 太复杂
- 不按 commit 审: 中间状态会相互抵消或覆盖, 单个 commit 没意义. GitHub 的 commit 子范围一般用来查 CI 在哪个 commit 挂了
- 仓库已有 SonarQube 一类 CI 时, 可以在 system prompt 里让审查不侧重和它重复的地方

他没讲的

- 展开工具一次给多少行, 调用次数有没有上限
- 补丁外读到的代码有问题报不报: 只评补丁, 还是整个文件都评
- 跨文件的定义和引用怎么取

怎么用到 HX-AI-Review (我的建议)

- 方案已经是这条路: batchHunks 把补丁推给 finder, repoTools 只读补看 (R7 push 为主). "补丁看没看完" 由覆盖记账回答: 任一批未审即覆盖不足
- 评注只落在 diff 的新增行上, 展开读到的行只当证据. 方案里 "finder 禁报 diff 之前已有的问题" 保持
- "缺 import, 缺定义" 一类候选: verifier 先读该文件的 import 段再判. K6 的 verifier 本来就有只读工具
- 不按 commit 审: diff 始终是 base 到 head; commit message 只作意图数据进 user 消息 (方案第 1 步)
- `CODE_FINDER_SYSTEM` 加一句: L0 确定性检查能抓的不报. 和讲者 "不侧重已有 CI" 是一个意思

## diff 渲染: 行号写进每一行, 模型不数行

<Takeaway>unified diff 只给 hunk 的起始行号, 中间要模型自己数. 改由代码把行号写在每一行前面, 建议块从此没再放错</Takeaway>

![return 是第几行: unified diff 要数, 渲染后的页面直接读 ##w600##](./fig-diff-render.drawio.svg)

事故里建议的内容是对的, 起止行号差了一行. 本该替换 119 到 121, 发到了 118 到 120, 函数名那行就被盖掉了. 人在网页上用鼠标选行, 不用数; 只有拿纯文本 diff 的模型要数

怎么用到 HX-AI-Review

- 把 [review-diff.ts](./review-diff.ts) 的 `parseUnified` 和 `renderHunk` 移到 `context-cr/src/review/render.ts`
- `batchHunks` 分好的每批先渲染, 再进 finder 的 user 消息; K2 要的新侧行号从此是页面上现成的
- 验收: multibyte 夹具里 return 那行显示 120; 同一输入渲染两次逐字相同 (K7)

<Fold title="细节: 页面格式和渲染代码" meta="规格 7 条, 两段代码">

前五条看得到讲者的幻灯片, 后两条是我替实现选的

- 文件头一行: `Modifying "路径"`, `Adding`, `Deleting`, `Renaming`. 不再出现 `diff --git`, `index`, `---`, `+++`
- hunk 头一行: W 个 `@`, 一个空格, 再接 unified diff 里 `@@ ... @@` 后面那段. W 是行号列的宽度
- 普通行: 行号右对齐到 W 位, 一个空格, 一个分隔符, 紧接代码原文和它自己的缩进
- 分隔符三种: `|` 不动, `+` 新增, `-` 删除. 删除行的行号列写 W 个 `.`, 没有行号
- 分隔符和代码之间不留空白, 否则模型要猜哪个空格属于格式, 哪个属于缩进
- 行号只有一列, 取 PR head 那一侧. 讲者口头说有改前改后两种行号, 幻灯片上只有一列 <Unsure />
- W 按整个文件的最大行号取位数; 改名写成 `Renaming "旧" to "新"` (都是我的推断)

把幻灯片上那段 multibyte.h 的 unified diff 喂进 review-diff.ts, `node review-diff.ts` 打印的页面

```text [第一轮给模型的页面]
Modifying "common/multibyte.h"
@@@ typedef    char            RCHAR_T;
114 | * Locale insensitive character category detection.
115 | */
116 |
117 +static __inline int
118 +issptab(CHAR_T ch)
119 +{
120 +       return ch == ' ' || ch == '\t';
121 +}
122 +
123 |static __inline int
124 |isatoz(CHAR_T c)
125 |{
```

渲染一个 hunk 的核心, 原样摘自 review-diff.ts

```ts [review-diff.ts 渲染一个 hunk]
const SEP: Record<Kind, string> = { ' ': '|', '+': '+', '-': '-' };
const width = (f: FileDiff) => Math.max(1, ...f.hunks.flatMap((h) => h.lines.map((l) => String(l.newNo ?? '').length)));
export const fileHeading = (f: FileDiff) =>
  f.op === 'Renaming' ? `Renaming "${f.oldPath}" to "${f.newPath}"` : `${f.op} "${f.op === 'Deleting' ? f.oldPath : f.newPath}"`;

export function renderHunk(h: Hunk, w: number): string[] {
  const out = ['@'.repeat(w) + (h.section ? ' ' + h.section : '')];
  for (const l of h.lines) {
    const col = l.kind === '-' ? '.'.repeat(w) : String(l.newNo).padStart(w);
    out.push(`${col} ${SEP[l.kind]}${l.text}`);
  }
  return out;
}
```

</Fold>

## 评论锚点: 只能评页面上出现过的行号

<Takeaway>渲染时顺手记下可评注的行号和讨论串 id. 模型填的每一项都按这两张表核, 不合格的退回模型重填</Takeaway>

![模型填的行号, 发出去之前怎么核 ##w600##](./fig-anchor.drawio.svg)

讲者只在提示词里限制行号. 提示词挡不住偶发的错, 发前核对是我补的. 做法照 HX-AI-Review 的 K2 闸门和 [Pi 那篇](../001-Pi-PR-Review-Agent/) 的 `finish_review`. 图里的两条错误是 review-diff.ts 自测的真实输出

怎么用到 HX-AI-Review

- `review/index.ts` 的 gate 改查可评注行号表; 不过的退回 finder 重填, 不再直接丢
- `CODE_FINDER_SYSTEM` 加一句: 只按页面上的行号评注, 行号是 `....` 的行不能评
- 候选加可选的 `startLine` 和 `suggestion`; verifier 照 K6 仍只收 path, line 和证据位置
- 验收: 夹具里让 finder 报 126 被退回; 跨 hunk 的区间被退回

<Fold title="细节: 核对规则和 GitHub 的限制" meta="7 条">

- 新评注的 `line` 和 `startLine` (单行可省) 都要在页面上, 而且落在同一个 hunk 里: GitHub 的多行评注不能跨 hunk
- 只有 `Hunk` 和 `Hunk (new)` 的行号进表. superseded 的行不在当前 head 的 diff 上, 只给模型读 (我的推断)
- 删除行没有行号, 评不上. 这和 K2 "删除行永不报告" 一致
- 建议块写在评注正文后面, 内容替换 `startLine` 到 `line` 这几行, 行数可以不同
- 发评注要带 head 的 commit sha, 评注落在 head 那一侧 (GraphQL 里 `side` 取 RIGHT)
- 回复, resolve, reopen 只能用页面上 `-- from 作者 (comment N ...)` 出现过的 N; resolve 只给开着的, reopen 只给已关的
- 锚点丢了的讨论串进 Past discussion: 只贴 GitHub API 给的 raw diff (评论的 `diffHunk` 字段), 第二行硬编码提醒别在这里打行内评注; 状态和普通讨论串共用, 模型能 reopen

</Fold>

## 上下文接续: 每轮相对 PR base 重画一整页

<Takeaway>再审不给模型两次 push 之间的 diff. 新旧两版都相对 PR 的 base 取 diff, 对齐成一页. 同一处的旧 hunk 标 superseded, 新的标 new, 讨论串插在中间</Takeaway>

![第二轮给模型的页面从哪来 ##w600##](./fig-rereview.drawio.svg)

常规思路是缓存上一轮, 把新 push 的 diff 追加进去. 那份 diff 是相对上一版代码的, 被删的一行可能是上次 push 才加的, 模型得自己记账; 缓存又改不了, 旧判断推翻不了

每轮重画以后, 只看最新一版也读得通. 讲者说一次再审约消耗 diff 大小两倍的上下文, 全是一次性的, 响应也跟着变快

怎么用到 HX-AI-Review

- 方案里 "第 3 轮起只审相对上一完成运行 head 的新 diff" 那条, 正是这里说的坑, 换成 `renderReReview`
- 上轮看过的 head 照 K3 只在运行完成时推进; POST /runs 另记这次的 GitHub review id
- 分批时讨论串跟着它的 hunk 进同一批, Past discussion 跟着文件走 (我的推断, 讲者是整页一次给)
- 验收: 同一处两次 push 的夹具, 顺序是 superseded, Discussion, new; force push 夹具出 Past discussion

<Fold title="细节: 再审算法和第二轮页面" meta="5 步, 一段输出">

第 1, 2, 5 步是讲者讲的; 第 3, 4 步里 "怎么判同一处" 和 "评论落在哪个 commit" 讲者没讲, 是我的推断

1. 每次发布后记下这次的 GitHub review id 和看过的 head sha
2. 再审时取两份 diff, 基线都是 PR 的 target: 一份到上次看过的 head, 一份到当前 head. 再取这个 PR 的全部讨论串
3. 按文件对齐 hunk: 基线侧的行区间有重叠就算同一处 (两版基线相同, 基线侧行号可以直接比). 两版逐行相同的标 `Hunk`, 只在旧版的标 superseded, 只在新版的标 new, 同一处旧的在前
4. 讨论串按首条评论落的 commit 定位: 评在上次 head 上的挂旧 hunk, 评在当前 head 上的挂新 hunk; 都找不到的 (rebase, force push) 进 Past discussion
5. 拼成整页交给模型

把幻灯片上的两个例子拼进一页, review-diff.ts 自测打印的第二轮页面如下. lld 那段是第二次 follow-up 改名, libcxx 那段是 force push 后丢了锚点

```text [第二轮给模型的页面]
Modifying "lld/ELF/Config.h"

Hunk (superseded)
@@@ struct Ctx : CommonLinkerContext {
801 |  // Pointer to the output of the embedded unoptimized dynamic debugging
802 |  // relocatable link.
803 |  std::unique_ptr<llvm::FileOutputBuffer> dynDbgOutput;
804 +  // GC roots for the dynamic debugging relocatable link.
805 +  SmallVector<llvm::StringRef, 0> dynDbgGCRoots;
806 +  // Mutex pool used by ObjFile::maybeCreateDynDbgGCInfo(). Use a pool of
807 +  // mutexes rather than one per object file.
808 +  std::vector<std::mutex> dynDbgGCMutexPool;
809 |};
810 |
811 |// The first two elements of versionDefinitions represent VER_NDX_LOCAL

Discussion
-- from smithp35 (comment 4379220937, line 805)
    could we call this `innerDynDbgGCRoots` it would then be obvious at the call
    site that these were for the inner object.
-- from nga888
    I'll probably go with `dynDbgInnerGCRoots`.

Hunk (new)
@@@ struct Ctx : CommonLinkerContext {
801 |  // Pointer to the output of the embedded unoptimized dynamic debugging
802 |  // relocatable link.
803 |  std::unique_ptr<llvm::FileOutputBuffer> dynDbgOutput;
804 +  // The "inner" GC roots for the dynamic debugging relocatable link.
805 +  SmallVector<llvm::StringRef, 0> dynDbgInnerGCRoots;
806 +  // Mutex pool used by ObjFile::maybeCreateDynDbgGCInfo(). Use a pool of
807 +  // mutexes rather than one per object file.
808 +  std::vector<std::mutex> dynDbgGCMutexPool;
809 |};
810 |
811 |// The first two elements of versionDefinitions represent VER_NDX_LOCAL

Past discussion on "libcxx/modules/std/utility.inc" (marked resolved)
(old hunk, baseline lost track)
@@ -89,6 +89,11 @@ export namespace std {
   using std::in_place_index;
   using std::in_place_index_t;
 
+#if _LIBCPP_STD_VER >= 26
+  using std::constant_wrapper;

-- from ldionne (comment 3364360599)
    Shouldn't that have been added in the `constant_wrapper` patch? If
    so, let's add it in a separate PR that is a small fix to the
    `constant_wrapper` PR already landed.
-- from huixie90
    https://github.com/llvm/llvm-project/pull/202038
```

模型读到这页, 能看出 805 行的改名建议已经照做, 该回一句再关掉. 可评注的只有 `Hunk (new)` 的 801 到 811

</Fold>

## 上下文准确性与工具: 页面由代码算好, 工具钉在这一轮的 head

<Takeaway>模型读到的上下文有三处会错: 自己数行号, 缓存里叠加的 diff, 只有 3 行上下文. 前两处靠渲染解决, 第三处靠工具; 工具只读, 不给 shell</Takeaway>

他讲了什么

- 行号: 建议块错位不是幻觉, 是从 unified diff 推行号推错了; 人看 diff 也得数. 解法见 diff 渲染一节
- 空白: 分隔符和代码之间不留空白, 否则模型要推哪个空格属于格式
- 叠加: 缓存的上下文改不了, 再审想推翻旧判断, 就得逼模型跟踪状态转移. 单看叠加的 diff, 人也不知道一行何时引入
- 用量: 每轮相对 base 重画, 上下文不随重审次数增长, 约 diff 的 2 倍, 一次性, 不碰长上下文, 响应也快
- Past discussion 的 raw diff 故意不转成带行号的 hunk, 再硬编码一行提醒别在上面打评注
- 工具调用用工作流框架内嵌的那种, 不是 MCP, 直接面向语言里的对象和数据结构; 输入输出和开销都记下, 他用 Langfuse 查
- 讲到的工具有两种: 展开折叠代码的; 读 URL 的. 回复功能上线时还没有读 URL, 用户就在回复里贴 URL, 后来补上
- 用户回复里的新信息, agent 用工具核实
- 不给 shell: Google 训练的模型有 tools 变体, 不会主动用 bash, 别家的没有. 一开始就不给 bash, 换模型时行为不变
- 换模型是设计之初就留的, 为了控成本. 他说单次审查在 20 到 40 美分之间
- 行号的约束只写在提示词里: 只能按页面上的行号评注

他没讲的

- 完整的工具清单和参数
- 工具读的是哪个 commit 的代码, 模型能不能指定
- 工具返回的代码带不带行号, 格式和页面是否一致
- 读 URL 有没有域名限制; 核实用户的话失败了怎么办

怎么用到 HX-AI-Review (我的建议)

- 工具钉在本轮 head sha: 服务代码用 `git show <head>:<path>` 取内容, 工具参数里没有 commit, 模型选不了版本
- 不直接读工作区: Actions 的 `pull_request` 事件里, GITHUB_SHA 是合并提交 `refs/pull/N/merge`, 不是 head ([GitHub 文档](https://docs.github.com/en/actions/reference/workflows-and-actions/events-that-trigger-workflows#pull_request)). 读工作区, 行号可能和页面对不上
- 按行号区间读文件, 就是他的展开按钮; 返回用页面同一格式, 行号, 分隔符, 代码
- 符号的定义和引用搜索, 他没讲, 我建议加; 先用现有 grep 顶上
- 读 URL (他后来加的): 只放行仓库配置里列的域名
- 不加 shell: tools.ts 保持 read, grep, find, ls 只读四件
- 工具读到的行号不进可评注表; 模型交的行号只按渲染时的表核 (见评论锚点)
- sessions.jsonl 里每次工具调用记上 head sha 和读的行区间, 复跑时对得上

## 收敛: 人做的事都在页面里, 结果一次发成一个 review

<Takeaway>不做 "你回一句, AI 回一句". 用户按 re-request review 触发完整一轮, 模型在页面里读到人回了什么, 改了什么. 不限制新意见, PR 也很快收敛到 approve</Takeaway>

![人做的事怎么让下一轮收敛到 APPROVE (示意, 讨论串和轮数是编的) ##w600##](./fig-converge.drawio.svg)

他讲了什么

- 试点后最普遍的反馈: 能不能回复 AI 的评注
- 没有回复时再跑一轮, AI 的注意力不在已解决的问题上, 会去找更不重要的问题; 用户对 PR 什么时候 approve 没有预期
- AI 看不见回复, 少了一条交流渠道. 读 URL 的工具上线前, 用户就在回复里贴 URL; 那时用户对第二代 agent 信心不强
- 触发不做成聊天. GitHub 上按 re-request review, 平台给 reviewer 发邮件, 同时触发事件跑 Actions 的 workflow
- Agent 不记得上一轮, 记忆全在渲染出来的讨论串里. 状态有三种: 开着, marked resolved, marked collapsed; 一个 hunk 可挂几轮的多串
- 结束状态加三样: 对各人的回复, 要 resolve 的讨论串 id, 要 reopen 的 id. 服务代码建 pending review, 一次发出
- 只改不回, 它看得出改动是否 resolve 了评注; 回了它会考虑, 回复里的新信息用工具核实; 只回不改也行
- 原话大意: 在不限制 agent 提出新意见的前提下, 基本上能很快向 approve 收敛
- 时间长了用户明白: 认真对待 AI 评注, 最后就是 approve. 之后在他们部门数百个代码库里迅速普及
- 问答里有人问: 是不是为让模型审代码做了一个全新的 diff 工具. 他说这是第一步, 扩展后连讨论串也算进去

他没讲的

- approve 的判定规则: 开着几串还算不算, 由模型还是代码定
- 后几轮新意见的范围: 没动的 hunk 还评不评, 怎么防它越审越偏
- 去重: 新意见和已关的讨论串说同一件事怎么办
- 轮数上限, 一直不收敛怎么办; 只 push 会不会触发
- 核实用户的话失败了怎么回; 收敛多快, 没给数字

限制第二轮只看旧问题, 会漏掉新 push 引入的问题. 所以新意见照样放开提, 但哪些能发, 我建议由代码定

怎么用到 HX-AI-Review (我的建议)

![第 2 轮起模型填的新评注过哪几道代码闸门 (我的建议) ##w600##](./fig-round-gate.drawio.svg)

- 触发改挂 `pull_request` 的 opened, ready_for_review, review_requested; 只 push 不审. 这改了 v0.3 每次 push 重审的行为, 要甲方拍板
- 新意见按 hunk 分: `Hunk (new)` 上照常审; 没动的 `Hunk` 上, 证据要引到 `Hunk (new)` 的某行才收, 否则算漂移丢掉
- 不按严重度挑: HX-AI-Review 只有 Warning 一个等级 (K1), 所以看证据引到哪
- 去重在代码里: 新候选和已 resolve 的讨论串同文件, 同 hunk, 同 category, 就改成 reopen 那串, 不开新串. 比对复用 K7 的指纹
- 结论在代码里定: 运行完成且开着的 AI 讨论串为 0 才 APPROVE, 否则 COMMENT; 覆盖不足强制 COMMENT. 模型填的结论只记录
- 不发 REQUEST_CHANGES: K1 规定 AI 发现不阻塞合并. 3 轮上限保持, rounds-to-pass 当收敛指标
- 用户回复里的新说法, 交 verifier 新会话用工具核实 (K6 不给 finder 论证); 核不实就回一句理由, 讨论串保持开着
- 模型的全部产出是一张表: 新评注, 各串的回复, resolve 和 reopen 的 id, 总评. verifier 之后组表, stepPublish 里加 GitHub 发布, 作者只收一封通知
- 验收: 一次运行在 PR 上只多一条 review; 没动的 hunk 上证据不引新 hunk 的候选被丢; 同处同类的候选变成 reopen

<Fold title="细节: 结束状态的类型和发布顺序" meta="类型, 4 个调用, 一段输出">

结束状态原样摘自 review-diff.ts. `suggestion` 是建议块的代码, 发布时由服务代码包成 suggestion 代码块

```ts [review-diff.ts 结束状态]
export type NewComment = { path: string; startLine?: number; line: number; body: string; suggestion?: string };
export type Outcome = {
  comments: NewComment[];                       // 新的行内评注
  replies: { commentId: number; body: string }[]; // 按讨论串首条评论 id 回复
  resolve: number[];                            // 要 mark resolved 的讨论串
  reopen: number[];                             // 要重新打开的讨论串
  verdict: 'APPROVE' | 'COMMENT' | 'REQUEST_CHANGES';
  summary: string;                              // review 的总评
};
```

讲者只说用 GraphQL 建 pending review 一次发出. 我对着 [GitHub 的 GraphQL schema](https://github.com/octokit/graphql-schema/blob/main/schema.graphql) 拆成这个顺序

1. `addPullRequestReview`: 带 `pullRequestId`, `commitOID` (当前 head) 和 `threads`, 不传 `event`, review 停在 pending
2. 每条回复一次 `addPullRequestReviewThreadReply`, 带上一步的 review id
3. `submitPullRequestReview`: `event` 取结论, `body` 取总评. 作者这时才收到通知
4. `resolveReviewThread` 和 `unresolveReviewThread` 不属于 review, 放在 Submit 之后 (顺序是我选的)

页面上给模型的是评论的数字 id, 这几个调用要讨论串的节点 id. 映射由服务代码在取数时记下. 上一节第二轮的表 (回复 smithp35, 关掉它, approve) 经 `toMutations` 翻出来的发布计划如下. `PR_kw`, `c2`, `PRRT_a` 是自测的假 id, 每个对象压成了一行

```json [toMutations 的输出]
[
 { "mutation": "addPullRequestReview", "input": { "pullRequestId": "PR_kw", "commitOID": "c2", "threads": [] } },
 { "mutation": "addPullRequestReviewThreadReply", "input": { "pullRequestReviewId": "$reviewId", "pullRequestReviewThreadId": "PRRT_a", "body": "改名已落地, 这条可以关了." } },
 { "mutation": "submitPullRequestReview", "input": { "pullRequestReviewId": "$reviewId", "event": "APPROVE", "body": "上轮的问题都已处理." } },
 { "mutation": "resolveReviewThread", "input": { "threadId": "PRRT_a" } }
]
```

</Fold>

<Fold title="细节: 落地时会撞上的 GitHub 限制" meta="3 条">

- re-request review 要求机器人是这个 PR 的 reviewer. 用 Actions 自带的 GITHUB_TOKEN 发的 review 能不能被 re-request, 我没核实; 不行就换 GitHub App 身份 <Unsure />
- 用 GITHUB_TOKEN 发 APPROVE, 仓库要打开 "Allow GitHub Actions to create and approve pull requests" <Unsure />
- 讨论串取数用 GraphQL 的 `reviewThreads`: `isResolved`, `isCollapsed`, 每条评论的 `originalCommit`, `originalLine`, `diffHunk`, 都在 schema 里

</Fold>

## 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务

<Takeaway>CGraph 的节点是 GNode 子类, init, run, destroy 都返回 CStatus. 注册时双向记下前驱和后继, 参数按 key 放进 pipeline 共享的参数管理器</Takeaway>

<AnalogyCard part="CGraph 的编排" like="Taskflow" same="都是 C++ 里建 DAG: 无依赖的节点先进线程池, 依赖跑完再跑后继" diff="Taskflow 的任务是 lambda, 原生不给参数传递和返回状态; CGraph 把这两样做进了 pipeline" />

Taskflow 的一个 lambda 写不下 "打开, 写入, 关闭" 三段; B 要用 A 算出的值时没有传值接口; 任务失败了上游也拿不到状态. CGraph 补的就是这三样

![CGraph 能编排的形状: 子图, 子图嵌套子图, 条件选择 ##w600##](./dag-orchestration.jpg)

调度的骨架只有两件事

![从依赖注册到任务执行: 注册时双向记录, 执行时依赖数归零入队 ##w600##](./dag-register-run.jpg)

- 注册: 节点在 `dependence_` 里记前驱, 前驱在 `run_before_` 里记它, `left_depend_` 设为前驱数
- 执行: 前驱为空的进线程池; 每个节点跑完, 后继的 `left_depend_` 原子减一, 归零的入队
- 参数: 注册时每个节点拿到 pipeline 那份参数表的指针, 同一个 key 拿到同一块地址; 读写包在 `CGRAPH_PARAM_READ_CODE_BLOCK` 一类的宏里加锁

<Fold title="细节: 条件节点, 多轮参数, 最长链路" meta="4 条">

- 条件节点做 M 选 1 和 M 选 N; GMutable 按前置节点的结果在同一个子图里切换执行形状. 讲者说这合 Agent 的需求: 先分析请求, 再决定开哪几个工具节点
- 一个 pipeline 可以 process 多轮, 参数的 reset 切面决定值带进下一轮还是每轮清零
- perf 给出每个节点耗时和最长链路: 把长链路上的活挪到别的分支并行
- 出错后的回滚只支持从头再跑; 单个节点想跑到成功为止, 可以用节点上的重试钩子 <Unsure />

</Fold>

## init 时标好形状, 纯串行退化成一个循环

<Takeaway>上一节的依赖计数是一般情况. CGraph 在 init 时把每个节点标成 link, root, tail 或普通, 运行时照形状走: 能在当前线程接着跑的不进线程池, 不用数的不数</Takeaway>

<AnalogyCard part="形状分析" like="编译器先做静态分析再生成代码" same="运行前看一遍整张图, 能确定的事不留到运行时" diff="不改任何执行顺序, 只省掉顺序已经确定处的原子减一和线程池投递" />

开销在每个节点都走一遍 "减计数, 投递, 唤醒". 最极端的是 32 个节点串成一条, 每一步都进一次线程池

![init 时给节点打的形状标签: A, B 是 header, C 是 link, D 是 root, H 是 tail ##w600##](./dag-shape-tags.jpg)

判定在 `GEngine::calcShape` ([GEngine.h](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GEngine.h#L37-L66))

- 只有一个后继, 且那个后继只有它一个前驱: LINKABLE
- 有后继, 且每个后继都只等它一个: ROOT
- 没有后继: TAIL; 其余是 NORMAL

节点跑完以后按形状分支, 原样摘自 [GDynamicEngine.cpp](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GDynamicEngine/GDynamicEngine.cpp#L189-L205)

```cpp
        case internal::GElementShape::LINKABLE:
            process(element->run_before_.front(), true);
            break;
        case internal::GElementShape::ROOT:
            for (auto* cur : element->run_before_) {
                process(cur, element->run_before_.back() == cur);
            }
            break;
        case internal::GElementShape::TAIL:
            {
                const auto curEndSize = finished_end_size_.fetch_add(1, std::memory_order_acq_rel) + 1;
                if (curEndSize == total_end_size_) {
                    CGRAPH_LOCK_GUARD lock(locker_.mtx_);
                    locker_.cv_.notify_one();
                }
            }
            break;
```

`process` 的第二个参数为 true 时在当前线程直接执行: link 不减计数, 当场接着跑后继; root 的后继也只等它, 最后一个留在当前线程. 完成计数只数 tail

`analysisDagType` 再看整张图: 只有一个开头, 其余全是 link, 就判成 ALL_SERIAL, 直接一个 while 循环依次跑

<DiagramSlot title="省下的调度开销有多少: CGraph 对 Taskflow 的耗时 (ns)" caption="空节点, 越低越好. 出处: 讲者的 benchmark 幻灯片, 讲者说已开源在其 GitHub, 我没复跑">
  <BarCompare data={[{ case: '32 节点纯并行, 8 线程', cgraph: 6881, taskflow: 14757 }, { case: '32 节点串行, 1 线程', cgraph: 78.8, taskflow: 8433 }, { case: '6 节点简单 DAG, 2 线程', cgraph: 1521, taskflow: 3947 }, { case: '64 节点 8×8 全连接, 8 线程', cgraph: 19683, taskflow: 20986 }]} x="case" series={[{ key: 'cgraph', label: 'CGraph' }, { key: 'taskflow', label: 'Taskflow' }]} horizontal height={300} valueLabel={(v) => v.toLocaleString('en-US')} />
</DiagramSlot>

串行那组差了 107 倍, 正是退化成循环的那条路. <Red>8×8 全连接只快 1.07 倍</Red>: 每个节点有 8 个前驱 8 个后继, 一个形状标签都用不上

<Fold title="细节: 线程池交接和图论算子" meta="4 条">

- 标准线程池的 commit 每次建 `packaged_task` 和 `future`; CGraph 给每个节点预先建好 `run_task_`, 在线程里直接判 CStatus, 出错才加锁写状态
- 最大并行度: 线程数超过它就是浪费
- 剪冗余边: B 依赖 A, C 依赖 A 和 B, 那 A 到 C 的边多余; 剪完常常变回一条链
- 判两节点能否并发: 不能并发的两个节点改同一参数可以不加锁

</Fold>

## 其余内容省流

- Mooncake (第二个 talk): coding agent 的请求大部分 token 之前读过, 把 KV cache 放进跨机共享池; 输入 token 命中率约从 11% 提到 58%. 读回来要比重算快才划算
- Mooncake 在 RL 里: 训练端按推理端的布局切好分片, 直接 RDMA 写过去, 权重更新从 53 秒降到 7 秒
- CGraph 其余: pycgraph 绑定可以和 C++ 节点混编, 数据互通不做类型转换
- cinatra (第四个 talk): HTTP 头默认上限 100 改 16; pipeline 分支挪进子协程, 协程帧内存降 24%; 用 memchr 批量找 `\r\n\r\n`, 从 826 ns 降到 70 ns

## 放到我的项目里

<Apply tiers={['unified diff 加报告', '行号写死的页面', '一个 pending review', '相对基线重画']} items={[{ path: 'HXLoLi/ai-docs/003-AI/005-代码审查/003-HX-AI-Review通用AI-CR方案/index.md', now: '发现进报告和 cf-admin, 没写给模型的 diff 带不带行号; 第 3 轮起只审相对上次 head 的新 diff', next: '先渲染, 工具钉 head 和锚点核对; 再结束状态, 三道闸门和 GitHub 发布, approve 由代码定; 最后用相对 base 重画换掉只审新 diff 那条', from: 0, to: 3, label: 'HX-AI-Review', target: '相对基线重画' }]} />

各节 "怎么用到" 的几条按这个顺序做: diff 渲染和工具钉 head, 评论锚点, 收敛里的触发, 闸门和发布, 最后上下文接续. 前两步不依赖 GitHub 发布, 可以先在报告里验收

每次运行把渲染的页面, 模型填的表和发布计划存进 R2, 和 background.json 放在一起. 拿存下的页面重跑状态机, 应当复现同一张表的结构

## 什么时候不成立

<Boundary items={['审查 Agent 没有开源, 成本, 普及度和 "再没放错" 都是讲者自述', '讲者的话来自 B 站 AI 字幕, 有识别错误; 记录 review id 用的组件没听清', '标了我的推断的几处 (hunk 怎么对齐, 评论落在哪个 commit, 发布调用的顺序, 分批) 讲者没讲, review-diff.ts 只在幻灯片的两个例子上自测过, 没对真 PR 跑', 'Past discussion 靠 GitHub API 给 raw diff, 换到别的代码审查平台要另做', '讲者没讲 approve 规则, 后几轮新意见的范围, 去重和工具清单; 三道闸门, 工具钉 head, 读 URL 限域名都是我的建议, 没在真 PR 上验证', 'GITHUB_SHA 是合并提交出自 GitHub 文档; HX-AI-Review 的 job 实际 checkout 哪个 ref, 我没看它的 workflow', 'CGraph 的 benchmark 是空节点; 节点里有真活时, 调度开销的占比会小得多', '形状标签按注册时的静态图算; GMutable 和条件节点运行时改形状后怎么处理, 视频没讲, 我也没查源码']} />

## 留着查

- 视频: [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/), 依次是审查 Agent, Mooncake, CGraph, cinatra 四个 talk
- CGraph 源码 (固定提交 0f3eb78): [GDynamicEngine.cpp](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GDynamicEngine/GDynamicEngine.cpp) 的 `setup`, `afterElementRun`, `serialRunAll`; [UThreadPool.inl](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/UtilsCtrl/ThreadPool/UThreadPool.inl#L17-L26) 的 `commit`
- 本篇的实现: [review-diff.ts](./review-diff.ts), `node review-diff.ts` 跑自测, 打印两轮页面, 校验结果和发布计划
- 同目录相关: [HX-AI-Review 通用 AI CR 方案](../003-HX-AI-Review通用AI-CR方案/), [Pi PR Review Agent](../001-Pi-PR-Review-Agent/)

<Recall items={[{ q: '审查 agent 为什么不 checkout 整个仓库, 再给它 bash 随便看?', a: <>工具限制全放开, 预算爆炸, 还不知道它有没有把补丁看完; 各家模型用 bash 的习惯不同, 换模型行为就变. 补丁整页推进去, 补丁外的用只读工具展开</> }, { q: '模型报 "缺少 import", 文件开头其实有. 根因在哪?', a: <>补丁只带前后 3 行, 它没看到文件开头. 给它按行号区间读文件的工具, 就像 GitHub 上点开折叠处</> }, { q: '模型输出的建议块起止行号是 118 到 120, 预览里函数签名那行被删了. 模型产生幻觉了吗?', a: <>多半没有. 内容是对的, 位置差一行: 它从 hunk 起点数错了, 该是 119 到 121. 给它行号写死的页面, 它就只读数不数行</> }, { q: '新格式里一行写成 805 +  SmallVector... , 分隔符后面那两个空格是格式加的吗?', a: <>不是, 是代码自己的缩进. 分隔符和代码之间不留空白, 否则模型要猜哪个空格属于格式</> }, { q: '提示词已经写了 "只按页面上的行号评注", 为什么还要在发布前用代码核一遍?', a: <>提示词挡不住偶发的错. 渲染时记下的行号表是确定的, 核不过的退回模型重填, PR 上就不会出现页面外的行号</> }, { q: '再审时把 "上次审查后新 push 的 diff" 追加到缓存的上下文里, 为什么不行?', a: <>那份 diff 相对上一版代码, 被删的行可能是上次 push 才加的, 模型得自己记账; 缓存也改不了. 每轮相对 PR 的 base 重画, 上下文约 2 倍 diff, 用完即弃</> }, { q: '用户 force push 以后, 原来挂在某个 hunk 下的讨论串怎么办?', a: <>锚点没了, 它挪到文件这一级当 Past discussion, 贴 GitHub 给的 raw diff, 不能打行内评注; 状态照旧, 模型仍能回复和 reopen</> }, { q: '为了让 PR 早点 approve, 第二轮只许模型看上一轮的问题, 行不行?', a: <>新 push 引入的问题会漏. 收敛靠讨论串都在页面里: 人改了或回了, 模型读得到就会关掉; 不限制新意见也会走到 approve</> }, { q: '第二轮没人回复, AI 又提了一串更小的问题. 为什么?', a: <>它看不到人回了什么, 注意力不在已解决的问题上, 就去找更不重要的. 把讨论串和回复渲染进页面; 我另建议没动的 hunk 上只收证据引到新 hunk 的候选</> }, { q: '读文件的工具, 让模型传一个 commit 参数行不行?', a: <>我建议不给. 工具钉在本轮 head, 由服务代码取; 模型挑错版本, 读到的行号就和页面对不上. Actions 里的 GITHUB_SHA 还是合并提交, 不是 head</> }, { q: 'HX-AI-Review 接这套时, 结论为什么不用 REQUEST_CHANGES?', a: <>它的 K1 规定 AI 发现恒为 Warning, 不阻塞合并. 所以只发 APPROVE 或 COMMENT, 覆盖不足时强制 COMMENT</> }, { q: 'CGraph 里 B 依赖 A, C 依赖 A 和 B, B 跑完要不要对 C 做原子减一?', a: <>要. C 有两个前驱, B 是 NORMAL, 按依赖计数走. 只有唯一后继且后继只有它一个前驱时 (LINKABLE) 才在当前线程接着跑. 剪掉 A 到 C 的冗余边后才变成一条链</> }, { q: '64 个节点 8×8 全连接, CGraph 为什么只比 Taskflow 快 7%?', a: <>每个节点都有 8 个前驱 8 个后继, 没有 link 和 root 可标, 每步都得原子减一并投递线程池, 省下的只有线程池交接那一点</> }]} />
