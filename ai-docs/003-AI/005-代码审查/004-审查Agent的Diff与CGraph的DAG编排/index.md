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

<Hook scene="一场 C++ 社区线上大会的录播里, 第一个 talk 讲自建的 AI 代码审查 Agent. 它发出的建议块偶尔错一行, 一点合并就把函数名那行删了; 试点后用户问得最多的是: 我能不能回复 AI 的评注" question="模型读得懂 diff, 为什么会把评注放错行? 人回了话, 下一轮审查怎么才能不越审越多?" answer={<>两个问题一个解法: 每轮由代码把 diff 渲染成一份写死行号, 挂好讨论串的文本页面, 模型只做判断. </>} lead="同场的 CGraph 是一个 C++ DAG 调度框架, 走的是同一个思路:" />

<Takeaway label="一句话">审查 Agent 像给模型现做一个 GitHub 的 Files changed 页: 行号, 讨论串, 新旧改动都画好; CGraph 像先跑一遍静态分析再执行的编译器</Takeaway>

各节的结论先列在这里

- 核心模型: 结构交给代码提前算好, 模型和调度器只做判断
- 一轮审查: 状态机是纯函数, 取数, 渲染, 校验, 发布都在它外面
- Diff 视图: 行号写进 diff, 删行无号, 分隔符紧贴代码
- 评注锚定: 只许评页面上的行号, 发之前代码按表再核一遍
- 再次审查: 每轮都相对 PR 基线重画, 旧 hunk 标 superseded, 讨论串插在中间
- 结束状态: 一张表, 服务代码建一个 pending review 一次发出
- 收敛: 讨论串在上下文里, 不限制新意见也会走向 approve
- 照着做: 接进 HX-AI-Review 的十二步, 每步带验收
- CGraph 编排: 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务
- CGraph 调度: init 时标好形状, 纯串行退化成一个循环, 比 Taskflow 快 107 倍
- 其余省流: Mooncake 的跨机 KV cache 池, cinatra 的几处小改动

![两边都是先算结构再执行: 审查 Agent 的一轮, CGraph 的一次 process ##w1000##](./overview.drawio.svg)

来源是 B 站录播 [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/), 四个 talk, 截图取自同一视频. CGraph 的实现另外对过源码, 固定在提交 [0f3eb78](https://github.com/ChunelFeng/CGraph/tree/0f3eb7821a9b06ee1d5f25d3445eb13114d84455)

## 结构交给代码提前算好, 模型和调度器只做判断

两个 talk 解决的是不同的问题, 落点却一样: 能算出来的东西不留给执行方去推

| | 谁提前算 | 算好了什么 | 执行方还剩什么 |
| --- | --- | --- | --- |
| 审查 Agent | 工作流外的服务代码 | 带行号的 diff, 挂在 hunk 上的讨论串, 新旧 hunk 的替代关系 | 判断哪里有问题, 回什么, 哪个讨论串该关 |
| CGraph | pipeline 的 init | 每个节点的形状, 整张图是串行, 并行还是一般 DAG | 跑节点的 run, 按形状决定下一步 |

审查 Agent 的另一半也是这样分的: 状态机最后只输出一个数据结构, 发评注, 回复, approve 都由状态机外的代码去做

## 一轮审查是个纯函数, 碰 GitHub 的只有它之后的代码

<Takeaway>状态机只读一份渲染好的页面, 只吐出一个数据结构. 取数, 渲染, 校验, 发布都在状态机外面, 重跑多少次都不会动到 PR</Takeaway>

<AnalogyCard part="审查的一轮" like="人在 GitHub 上做一次 review" same="先看 Files changed, 需要时点开折叠的上下文, 评注先攒着, 最后一次 Submit" diff="页面由代码现渲染成文本; 模型交出的只是一张表, 按 Submit 的是服务代码" />

朴素做法是拿 Claude Code 一类通用 Agent 加个自动化: checkout PR, 给它 shell, 让它自己看 diff, 自己发评论. 讲者说这样能审, 但可能多花几倍的钱

坏在三处. 工具权限得全开, 否则连它有没有把补丁从头看到尾都不知道. 它会直接改外部世界, 同一个 PR 没法反复试提示词. 换个模型, 用不用 bash 的习惯一变, 行为就跟着变

讲者的搭法要三样: LangGraph 一类工作流, 框架内嵌的工具调用 (不是 MCP), Langfuse 一类跟踪框架. 工作流把 Agent 的关键步骤表示成状态机

一轮按下面的顺序跑. 讲者给的是原则, 括号里标了哪些是我按原则补的拆分

1. 触发: 首轮在 PR 提交后跑 (具体事件讲者没说, GitHub 上我会挂 `pull_request` 的 opened 和 ready_for_review). 再审只由平台的 "再次审查" 事件触发, 用户回复不触发, 见后面收敛一节
2. 取数, 有副作用: PR 的 target 和 head, unified diff, 这个 PR 以前每次审查的 review id 和上次看过的 commit, 全部讨论串
3. 渲染, 纯函数: 首轮画行号写死的 diff; 再审画 Transitional Diff, 讨论串插在 hunk 之间. 这一步全是代码
4. 状态机, 除模型调用外不碰外部: 模型读页面, 用工具补看代码, 最后进结束状态, 输出一张表. 中间有哪些状态讲者没列 <Unsure />
5. 校验, 纯函数: 表里的行号和讨论串 id 必须在页面上出现过 (讲者没讲这一步, 我补的, 见后面一节)
6. 发布, 有副作用: 服务代码把表翻成 GitHub GraphQL 调用, 建一个 pending review 一次发出
7. 记账: 存下这次的 review id 和 head sha, 下一轮用它找锚点

状态机写成函数式, 讲者的理由是同一个输入可以这里改改那里改改反复测. 每个状态的输入输出都记下来, 用来调试, 也能从某个状态接着往下跑

工具调用不是状态机里的状态, 调用过程也要记. 状态最好能异步执行: 一轮跑几分钟很正常, 服务很多用户时得能中途挂起

跟踪用 Langfuse: 它有协议, 不用 LangGraph 也能接. 它记下每一步的入参和产出, 工具调用历史和开销, 带一个能搜索的 UI

<Fold title="细节: 为什么是补丁加工具, 不给 shell" meta="4 条">

- 只看补丁会撞上 Missing import: import 在文件开头没改, 补丁只带前后三行, Agent 就报缺 import
- checkout 整个仓库给通用 Agent 看, 代码全一些, 预算会失控. 讲者选了补丁加工具: 像 GitHub 上点开折叠代码的那个按钮, 工具只补看代码
- 不给 shell. 讲者说 Google 的模型有 tools 变体, 不会主动用 bash, 别家没有; 一开始就不给 bash, 换模型时行为不会变 <Unsure />
- 具体给了哪几个工具讲者没列. 回复功能上线后一阵还不能用工具看网页, 有用户在回复里贴 URL, 后来才补上

</Fold>

<Fold title="细节: 成本和换模型" meta="4 条">

- 一次审查 20 到 40 美分. 讲者转述 Copilot 的深度审查约 40 美分到 2 美元, 自己用的也不是什么了不起的模型
- 即便如此, 它仍是公司内部在 Claude 上花钱最快的 AI 工作流 (字幕作 cloud) <Unsure />
- 换模型从设计之初就要能做: 同样的钱, 新模型响应更快, 也不太会中途失败重试, 审一个 PR 不至于花十几分钟
- 自建还能避开和 SonarQube (字幕作 sa cube) 一类现有 CI 重复的检查, 自己控制系统提示词

</Fold>

## 行号写进 diff, 评注只能落在图上有的行号

<Takeaway>给模型的 diff 每行都带新文件的行号, 删掉的行没有行号. 提示词只许它按图上出现的行号发评注, 建议块从此没再放错</Takeaway>

<AnalogyCard part="重新设计的 diff" like="GitHub 网页上 Files changed 的行号栏" same="每行旁边就是改后的行号, 评注直接挂在那一行" diff="给模型的是纯文本, 分隔符紧贴代码, 不留需要它去猜的空白" />

GitHub 的建议块 (suggestion block) 能让作者一键合并评注里的改法. Agent 也学会了发它, 只是改一下结束状态的输出类型. 结果偶尔 "驴头不对马嘴"

![建议块错一行时长什么样: 本该盖 R119 到 R121, 发到了 R118 到 R120 ##w900##](./cr-suggestion-misplaced.jpg)

右边的预览里, `issptab(CHAR_T ch)` 那行被建议块盖掉了. 不细看会以为是模型幻觉, 其实内容对, 位置错了一行

朴素做法是把 unified diff 交给模型, 让它在输出里填起止行号. 行内评注确实要新文件的起止行号

坏在 unified diff 只给每个 hunk 的起点, 中间的行号要自己数

![unified diff 里, return 那行是新文件第几行? ##w900##](./cr-which-line.jpg)

答案是 120: 从 `+114` 往下数, 空行和 `*/` 也算. 人在网页上用鼠标选行, 不用数; 要数行号的只有拿到纯文本 diff 的模型

另一条路是让 Agent 直接改文件, 再把 git diff 转成带行号的建议块. 讲者没走: 它可能改补丁之外的文件, 那就得另做自动提 PR

修法是弃用 unified diff. 用现成的解析器拆成 PatchSet, 文件, hunk, 再写一个生成器输出新格式

![讲者幻灯片上的新格式: 行号写死, 删行用 .... 占位, @@@@ 和行号列一样宽 ##w900##](./cr-new-diff.jpg)

格式规格如下, 前五条看得到幻灯片, 后两条是幻灯片分不出来, 我替实现选的

- 文件头一行: `Modifying "路径"`, `Adding "路径"`, `Deleting "路径"`, `Renaming ...`. 不再出现 `diff --git`, `index`, `---`, `+++`, `/dev/null`
- hunk 头一行: W 个 `@`, 一个空格, 再接 unified diff 里 `@@ ... @@` 后面那段 (函数签名那类 context line). W 是行号列的宽度
- 普通行: 行号右对齐到 W 位, 一个空格, 一个分隔符, 紧接代码原文和它自己的缩进
- 分隔符三种: `|` 不动, `+` 新增, `-` 删除. 删除行的行号列写 W 个 `.`
- 分隔符和代码之间不留空白. 讲者最初留了空格, 模型就要推断这个空格和缩进的空格有什么区别
- 行号只有一列, 取 PR head 那一侧. 讲者口头说新格式带改前改后两种行号, 幻灯片上只有一列 <Unsure />
- W 按整个文件的最大行号取位数 (我的推断); 改名那行写成 `Renaming "旧" to "新"` (我的推断)

同目录的 [review-diff.ts](./review-diff.ts) 按这份规格实现了解析和渲染, 只用 Node 内置能力. 把幻灯片上那段 multibyte.h 的 unified diff 喂进去, `node review-diff.ts` 打印出来是这样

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

return 那行不用数了, 就是 120. 渲染器的核心只有这几行, 下面原样摘自 review-diff.ts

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

`parseUnified` 在同一个文件里, 解析时给每行记下旧行号和新行号. 删除行只有旧行号, 所以渲染出来是 `....`

<Gold>评注只能落在图上有行号的行</Gold>. 讲者说这个 bug 的意义超过它本身: 它让团队把 diff 当成给模型看的界面来设计, 后面的再次审查就建在这上面

## 模型只能挑页面上的行号, 发出去之前代码再核一遍

<Takeaway>渲染时顺手记一张 "可评注行号表". 提示词只许模型按页面上的行号评注; 服务代码发之前拿这张表核一遍, 不合格的退回模型重填</Takeaway>

<AnalogyCard part="评注锚定" like="GitHub 网页上 diff 行旁边的加号" same="只有显示出来的行才有加号, 被删的行和折叠的行点不了" diff="模型可以往表里写任意数字, 加号挡不住它, 得有代码在发之前拦" />

讲者只讲了提示词这一半: 告诉模型只能根据图上的行号加评注. 提示词挡不住偶发的错数, 所以我按 [HX-AI-Review](../003-HX-AI-Review通用AI-CR方案/) 的 K2 闸门和 [Pi 那篇](../001-Pi-PR-Review-Agent/) 的 `finish_review` 补了发前核对

规则逐条列在这里, 后面三条是 GitHub 自己的限制

- 新评注的结束行 `line` 和起始行 `startLine` (单行可省) 都必须在页面上出现过, 而且落在同一个 hunk 里
- 只有 `Hunk` 和 `Hunk (new)` 的行号能评. `Hunk (superseded)` 和 Past discussion 里的行号只给模型读 (我的推断: 它们不在当前 head 的 diff 上)
- 删除行 `....` 没有行号, 评不上. 这和 K2 "删除行永不报告" 一致
- 建议块写在评注正文后面, 是一个 suggestion 代码块, 内容替换 `startLine` 到 `line` 这几行, 行数可以不同
- 发评注要带 head 的 commit sha, 评注落在 PR head 那一侧 (GraphQL 里 `side` 取 RIGHT)
- 多行评注不能跨 hunk. 校验里 "落在同一个 hunk" 就是为这条

拿上面的例子说, 想把 `{`, return, `}` 三行换掉, 区间是 R119 到 R121. 事故里发到 R118 到 R120, 函数名那行就被盖掉了

讨论串也一样核: 回复, resolve, reopen 只能用页面上 `-- from 作者 (comment N ...)` 出现过的 N. resolve 只给没关的讨论串, reopen 只给已经 resolved 的

校验失败不直接丢. 照 `finish_review` 的做法, 错误作为工具错误返回模型, 它在同一个会话里重填一次. 下面是 review-diff.ts 自测里两张表的校验结果, 第二张把结束行写成了 126

```text [validateOutcome 的输出]
ok: []
bad: ["common/multibyte.h:126: 页面上没有这个行号"]
```

## 每轮都相对 PR 基线重画, 旧 hunk 标 superseded

<Takeaway>再审时不给模型 "两次 push 之间的 diff". 新旧两版都相对 PR 的 target 画出来, 同一处的旧 hunk 标 superseded, 新的标 new, 讨论串插在中间</Takeaway>

<AnalogyCard part="Transitional Diff" like="C++ 标准库 issue 页上的 Previous resolution [SUPERSEDED]" same="新旧方案并排, 都写成相对同一份标准的改法" diff="每个 hunk 下的讨论串也一起渲染进去, 丢了锚点的单独放" />

用户能回复以后, 就要有第二轮. 常规思路是开 context caching, 保留上一轮的状态, 把两次审查之间的新改动接在后面, 上下文太长再自动压缩

这条路的坑在于缓存的上下文不能改, 再审却要推翻之前的判断. 新改动只能写成 "在上一版代码上的 diff"

![两个 diff 之间的 diff: 被删的那行, 是第一次 push 才加进来的 ##w900##](./cr-diff-of-diff.jpg)

单看这个 hunk, 人也说不出某行是哪次引入的. 模型得自己记账, push 次数越多中间状态越乱

按 commit 看也一样. 讲者的建议是最好别看 commit: 中间 commit 会互相抵消, 互相覆盖. GitHub 的 commit 范围视图, 一般只拿来查 CI 为什么在某个 commit 上挂了

修法是只记相对基线的修改. 两版都以 PR 自己的 target 为基线, 新旧 hunk 是替代关系不是叠加, 只看最新一版也读得通

再审一轮的算法如下. 第 1, 2, 5 步是讲者讲的, 第 3, 4 步里 "怎么判同一处" 和 "评论落在哪个 commit" 讲者没讲, 是我的推断

1. 每次发布后记下这次的 GitHub review id 和看过的 head sha. 讲者用什么组件存没听清, 字幕作 "ERROA" <Unsure />
2. 再审时取两份 diff, 基线都是 PR 的 target: 一份到上次看过的 head, 一份到当前 head. 再取这个 PR 的全部讨论串
3. 按文件对齐 hunk. 两版逐行相同的标 `Hunk`; 只在旧版的标 `Hunk (superseded)`; 只在新版的标 `Hunk (new)`. 按基线上的位置排, 同一处旧的在前
4. 讨论串按首条评论落的 commit 定位: 评在上次 head 上的, 挂到旧版那个 hunk 下面; 评在当前 head 上的, 挂到新版. 都找不到的 (rebase, force push, 评在中间 commit 上) 进 Past discussion
5. 拼成整页交给模型. 只拼 `Hunk` 和 `Hunk (new)` 得到新版, 只拼 `Hunk` 和 `Hunk (superseded)` 得到旧版

"同一处" 我用基线侧的行区间有没有重叠来判. 两版的基线相同, 基线侧的行号可以直接比; 新文件侧的行号会被前面的 hunk 推移, 不能直接比

讨论串的写法照幻灯片: 先一行 `Discussion`, 再每条评论一行 `-- from 作者`, 正文缩进四格. 首条评论带 comment id 和行号, 模型回复和关闭都用这个 id

讨论串的状态有三种: 没有状态 (开着), marked resolved, marked collapsed

幻灯片只在 Past discussion 头上写了状态, 我把 Discussion 也照这个格式加在第一行后面 (我的推断)

锚点丢了的讨论串放在文件这一级. 幻灯片列了它的四条规矩

- 第一行取代文件头, 写明 marked resolved, 下一行是 "old hunk, baseline lost track"
- 第二行是硬编码的, 提醒模型别在这上面打 inline comment
- 讨论串的状态和 Discussion 共用, 所以模型能重新打开它
- raw diff 由 GitHub API 提供, 故意不转成带行号的格式. GraphQL 里评论的 `diffHunk` 字段就是它 (我的推断)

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

模型读到这页, 能看出 805 行的改名建议已经照做, 该回一句再关掉. 这一页可评注的只有 `Hunk (new)` 的 801 到 811

结果是上下文不随审查次数增长: 讲者说每次重新审查大约消耗 diff 大小两倍的 context, 全是一次性的. 不用缓存也不用压缩, 响应也跟着快了

<Fold title="细节: Transitional Diff 的数据结构" meta="3 条">

- 在解析器的 PatchSet, 文件, hunk 上扩一层: 文件下面挂 Variants, 有 Hunk 和 Discussion 两种; 锚点丢了的放进文件级的 Past discussion, 带 raw diff 和评论
- 一个 hunk 下面可以挂多个讨论串, 它们可能来自不同轮次的审查
- 实现在 review-diff.ts 的 `renderReReview`. 只有 superseded 的 hunk 不进可评注行号表

</Fold>

## 结束状态是一张表, 服务代码把它发成一个 review

<Takeaway>模型的全部产出是一个数据结构: 新评注, 每个讨论串的回复, 要关和要重开的 id, 结论和总评. 服务代码建一个 pending review 一次发出, 模型从不直接调 GitHub</Takeaway>

<AnalogyCard part="发布" like="人工 review 时的 Start a review" same="评注和回复先攒着, 最后一次 Submit, 作者只收到一封通知" diff="resolve 和 reopen 不在 review 里, 要在 Submit 之后单独调" />

最早的结束状态只有三样: 全部 inline comments, 总结性的 comment body, approve 还是 reject

加上回复功能后再加三样: 针对各讨论串的回复, 要 mark resolved 的讨论串 id, 要重新打开的讨论串 id

写成类型就是下面这样, 原样摘自 review-diff.ts. `suggestion` 是建议块的代码, 发布时由服务代码包成 suggestion 代码块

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

讲者说的结论是 approve 或 reject

GitHub 的 review 事件有 APPROVE, COMMENT, REQUEST_CHANGES 三种, reject 对应 REQUEST_CHANGES; 只评不表态时用 COMMENT

讲者只说用 GraphQL API 建 pending review, 一次性发出全部 inline comments 和回复. 我对着 [GitHub 的 GraphQL schema](https://github.com/octokit/graphql-schema/blob/main/schema.graphql) 把它拆成下面的顺序

1. `addPullRequestReview`: 带 `pullRequestId`, `commitOID` (当前 head) 和 `threads`. 不传 `event`, review 就停在 pending
2. 每条回复一次 `addPullRequestReviewThreadReply`, 带上一步的 `pullRequestReviewId`, 回复就进了这个 pending review
3. `submitPullRequestReview`: `event` 取结论, `body` 取总评. 作者这时才收到通知
4. `resolveReviewThread` 和 `unresolveReviewThread` 各调一次. 它们不属于 review, 放在 Submit 之后, 作者先看到回复再看到讨论串关掉 (顺序是我选的)

页面上给模型看的是评论的数字 id, 这几个调用要讨论串的节点 id. 映射由服务代码在取数时记下, 模型不碰节点 id

上一节那张第二轮的表 (回复 smithp35 那条, 关掉它, approve), review-diff.ts 的 `toMutations` 翻出来的发布计划是

```json [toMutations 的输出]
[
 { "mutation": "addPullRequestReview", "input": { "pullRequestId": "PR_kw", "commitOID": "c2", "threads": [] } },
 { "mutation": "addPullRequestReviewThreadReply", "input": { "pullRequestReviewId": "$reviewId", "pullRequestReviewThreadId": "PRRT_a", "body": "改名已落地, 这条可以关了." } },
 { "mutation": "submitPullRequestReview", "input": { "pullRequestReviewId": "$reviewId", "event": "APPROVE", "body": "上轮的问题都已处理." } },
 { "mutation": "resolveReviewThread", "input": { "threadId": "PRRT_a" } }
]
```

`PR_kw`, `c2`, `PRRT_a` 是自测里的假 id, `$reviewId` 是第一步返回的 review 节点 id. 输出原本是缩进格式, 这里每个对象压成了一行

<Red>模型从不直接调 GitHub, 它只填一张表</Red>. 表能落盘, 同一张表可以重放发布; 换模型, 改提示词, 都不会让 PR 上多出一条半截的评论

## 讨论串在上下文里, 不限制新意见也会走向 approve

<Takeaway>不做 "你回一句, AI 回一句". 用户按平台的再次审查触发完整一轮, 模型在页面里读到人回了什么, 改了什么; 不限制它提新意见, PR 也能很快收敛到 approve</Takeaway>

<AnalogyCard part="人工介入后的再审" like="人类 reviewer 的第二轮" same="先翻上次的评注, 看作者改了还是回了理由, 再看新改动" diff="Agent 不记得上一轮, 记忆全在渲染出来的讨论串里; 讨论串丢了锚点, 也还在文件级挂着" />

试点后最广泛的反馈是 "我能不能回复 AI 的评注". 没有互动时, 第二轮 AI 的注意力不在已解决的问题上, 会找别的更不重要的问题, 用户对 approve 没有预期

AI 那头也少了一个收信息的渠道. 回复功能刚上线时 AI 还不能用工具看网页, 就有用户在回复里贴 URL

第一反应是做成聊天机器人, 每条回复立刻回一条. 讲者说不需要: 代码审查平台本来就有 "发起再次审查" 的事件

GitHub 上是 PR 页的 re-request review 按钮, 按下给 reviewer 发邮件, 同时触发 Actions 里的工作流. 幻灯片上还列了 Swarm 和 Phabricator 的对应做法

两次审查之间用户回的话, 下一轮都在讨论串里, 模型一次读齐. 顺手的修法是限制第二轮只看上次的问题, 或者干脆不许提新意见

讲者没这么做, 新意见照样放开提. 限制了, 新 push 引入的问题就漏了 (这一句是我的推断)

收敛靠的是 Agent 读得到人做了什么. 幻灯片 "接纳程度" 一页按讲者的话是这四条

- Agent 能理解一个修改是否 resolve 了之前的评注; 用户两次审查之间只改不回, 也没问题
- 它会考虑用户的回复, 也会用工具验证用户给的 new information; 用户只回不改, 也没问题
- 在不限制 Agent 提出新意见的前提下, PR 基本上能很快向 approve 收敛
- 时间长了, 用户开始理解: 只要认真对待 AI 的评注, 最终就会 approve

approve 不靠规则触发. 上一轮的讨论串都被回复或关掉, 新 hunk 里也没新问题, 模型就在结束状态里填 APPROVE. 讲者没给判定条件, 这是我对 "收敛" 的读法

结果是这个 Agent 在讲者所在 division 的数百个代码库里很快普及. 讲者的总结只有一句: 先想明白问题在哪, 不要从已知的解决方案倒推

## 照着做: 接进 HX-AI-Review 的顺序

<Takeaway>HX-AI-Review 已经有一半: 只读工具, 新侧行号的闸门, 运行完成才推进的 last_sha. 缺的是渲染页面, 结束状态这张表, 发到 PR 上的那一步, 和再审时的 Transitional Diff</Takeaway>

下面按做的顺序排, 每步写改哪, 怎么验收. 模块名取自 [HX-AI-Review 方案](../003-HX-AI-Review通用AI-CR方案/); 那篇只写了发现进报告和 cf-admin, 没写发 PR 行内评注, 所以第 4 步是新加的

1. 渲染器. 把 review-diff.ts 的 `parseUnified` 和 `renderHunk` 移到 `context-cr/src/review/render.ts`. `batchHunks` 分好的每批先渲染, 再进 finder 的 user 消息. 验收: multibyte 夹具里 return 那行显示 120; 同一输入渲染两次逐字相同 (K7)
2. 提示词和闸门. `CODE_FINDER_SYSTEM` 加一句: 只按页面上出现的行号评注, 行号是 `....` 的行不能评. `review/index.ts` 的 gate 改查渲染时记下的可评注行号表, 不过的作为工具错误退回 finder. 验收: 夹具里让 finder 报 126, 被退回; 跨 hunk 的区间被退回
3. 建议块. 候选加可选的 `startLine` 和 `suggestion`. verifier 仍只收 path, line, category 和证据位置 (K6), 不看建议块. 验收: 夹具发出 R119 到 R121 的建议块, GitHub 预览里盖住的是 `{`, return, `}` 三行
4. 结束状态和发布. verifier 之后把确认的候选组成 `Outcome`, stepPublish 里加 GitHub 发布, 调用顺序照上一节. 验收: 一次运行在 PR 上只多一条 review, 作者只收到一封通知
5. 结论只用 APPROVE 和 COMMENT. K1 规定 AI 发现不阻塞合并, 所以不发 REQUEST_CHANGES; coverage.complete 为 false 时强制 COMMENT. 验收: 构造一次不完整运行, 发出的 review 不是 APPROVE
6. 记锚点. POST /runs 加两个可选字段: GitHub review id 和这次看过的 head sha, 只在运行完成时写 (K3). 验收: 不完整运行之后, 下一轮的锚点仍是上一次完成运行的 head
7. 触发. workflow 挂 `pull_request` 的 opened, ready_for_review, review_requested; 只 push 不审. 这改了 v0.3 每次 push 都重审的行为, 要甲方拍板. 验收: 按 re-request review 后 job 跑起来; 只 push 不跑
8. Transitional Diff. 第 2 轮起取两份相对基线的 diff 和全部讨论串, 用 `renderReReview` 出页面. 它替换方案里 "第 3 轮起只审相对上一完成运行 head 的新 diff" 那条, 那条正是讲者说的坑. 验收: 同一处两次 push 的夹具, 顺序是 superseded, Discussion, new; force push 夹具出 Past discussion
9. 分批. hunk 带着挂在它下面的讨论串进同一批; Past discussion 跟它的文件走 (我的推断, 讲者是整页一次给). 验收: 每个讨论串只出现在一个批次里
10. 回复, resolve, reopen. `Outcome` 里这三项由 finder 填, 校验照上一节. 模型关掉的讨论串, 对应发现在 cf-admin 也标 resolved, 仍受 K3 约束. 验收: K3 的两条判据照旧通过
11. 收敛. 不限制新意见; 方案里 3 轮上限保持, 第 4 轮起只在总评首行提示. 验收: 方案 eval 里的 rounds-to-pass 不升, 噪声率不升
12. 记账. 每次运行把渲染页面, `Outcome` 和发布计划存进 R2, 和 background.json 放在一起; 已有的 sessions.jsonl 记工具调用. 验收: 拿存下的页面重跑状态机, 能复现同一张表的结构

<Fold title="细节: 落地时会撞上的 GitHub 限制" meta="3 条">

- re-request review 要求机器人是这个 PR 的 reviewer. 用 Actions 自带的 GITHUB_TOKEN 发的 review 能不能被 re-request, 我没核实; 不行就换 GitHub App 身份 <Unsure />
- 用 GITHUB_TOKEN 发 APPROVE, 仓库要打开 "Allow GitHub Actions to create and approve pull requests" <Unsure />
- 讨论串取数用 GraphQL 的 `reviewThreads`: `isResolved`, `isCollapsed`, 每条评论的 `originalCommit`, `originalLine`, `diffHunk`, 都在 schema 里

</Fold>

## 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务

<Takeaway>CGraph 的节点是 GNode 子类, init, run, destroy 都返回 CStatus. 注册时双向记下前驱和后继, 参数按 key 放进 pipeline 共享的参数管理器</Takeaway>

<AnalogyCard part="CGraph 的编排" like="Taskflow" same="都是 C++ 里建 DAG: 无依赖的节点先进线程池, 依赖跑完再跑后继" diff="Taskflow 的任务是 lambda, 原生不给参数传递和返回状态; CGraph 把这两样做进了 pipeline" />

讲者拿 Taskflow 对照: 建四个 lambda, `A.precede(B, C)`, `D.succeed(B, C)`, 一个 ABCD 的 DAG 就好了

写业务时它不够用. 往文件写几句话, 天然分打开 fd, 写入, 关 fd 三段, 用一个 lambda 不好表达

B, C 依赖 A, 多半是因为要用 A 算出的值, Taskflow 原生没有传值的接口. 任务也可能失败, 上游要拿到结果才知道流程是否 OK

CGraph 的回答是三样. 节点分 init, run, destroy 三个函数; 都返回 CStatus, 出错就结束整个 pipeline

错误由 process 返回, 上游知道哪个节点出了什么错; 第三样是跨节点传参

编排能力从简单 DAG 一直到条件分支

![CGraph 能编排的形状: 子图, 子图嵌套子图, 条件选择 ##w900##](./dag-orchestration.jpg)

条件节点做 M 选 1 (按得分挑一个跑) 和 M 选 N (超过 60 分的都跑). 再往上是 GMutable: 按前置节点的结果, 在同一个子图里切换执行形状

讲者说这正合 Agent 的需求: 本地十个工具, 先在 node A 里分析请求, 再决定开哪几个节点, 怎么组合

调度本身只有两件事, 讲者用简化版 CGraph-lite 演示

![从依赖注册到任务执行: 注册时双向记录, 执行时依赖数归零入队 ##w1000##](./dag-register-run.jpg)

注册时, 节点在 `dependence_` 里记前驱, 前驱在 `run_before_` 里记它, 再把 `left_depend_` 设为前驱数

执行时, 前驱为空的节点进线程池; 每个节点跑完, 把后继的 `left_depend_` 原子减一, 归零的入队. 完成数等于节点数时 pipeline 结束

参数也挂在 pipeline 上. 注册时把 pipeline 的参数管理器指针注入每个节点, 同一个 key 拿到同一块地址

B 和 C 并发对同一个参数 `i++` 会出数据竞争, 所以读写都包在 `CGRAPH_PARAM_READ_CODE_BLOCK` 一类的宏里, 进互斥区

<Fold title="细节: 多轮参数, 最长链路, 存图" meta="4 条">

- 一个 pipeline 可以 process 多轮. 参数的 reset 切面决定值是带进下一轮, 还是每轮清零
- 一键 dump 成 graphviz 结构; perf 给出每个节点耗时和最长链路, 比火焰图多一种优化手段: 把长链路上的活挪到别的分支并行
- 存图不用 JSON 或 protobuf: 不想引三方库, 用静态反射自定义了一套二进制编码, 子图, 条件和在线参数都能存下来
- 出错后的回滚只支持从头再跑; 单个节点想跑到成功为止, 可以用节点上的重试钩子 <Unsure />

</Fold>

## init 时标好形状, 纯串行退化成一个循环

<Takeaway>上一节的依赖计数是一般情况. CGraph 在 init 时把每个节点标成 link, root, tail 或普通, 运行时照形状走: 能在当前线程接着跑的不进线程池, 不用数的不数</Takeaway>

<AnalogyCard part="形状分析" like="编译器先做静态分析再生成代码" same="运行前看一遍整张图, 能确定的事不留到运行时" diff="不改任何执行顺序, 只省掉顺序已经确定处的原子减一和线程池投递" />

讲者说优化 DAG 引擎有三个方向: 线程池本身, 图的解读, 两者的交接

只换线程池是朴素做法. 讲者的线程池实测约是简单线程池的两倍, 但这节不讲它

开销还在每个节点都走一遍 "减计数, 投递, 唤醒". 最极端的是 32 个节点串成一条链, 每一步都要进一次线程池

所以在 init 时先分析一遍图

![init 时给节点打的形状标签: A, B 是 header, C 是 link, D 是 root, H 是 tail ##w900##](./dag-shape-tags.jpg)

源码里的判定在 `GEngine::calcShape`, 按顺序

- 只有一个后继, 且那个后继只有它一个前驱 (绑定的线程也相同): LINKABLE
- 有后继, 且每个后继都只等它一个: ROOT
- 没有后继: TAIL; 其余是 NORMAL
- 没有前驱的节点在 `mark` 里收进 `front_element_arr_`, 幻灯片管它叫 header ([GEngine.h](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GEngine.h#L37-L66))

节点跑完以后按形状分支, 下面原样摘自 [GDynamicEngine.cpp](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GDynamicEngine/GDynamicEngine.cpp#L189-L205)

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

`process` 的第二个参数为 true 时, 在当前线程直接执行. 所以 link 跑完不减计数, 当场接着跑后继; root 的每个后继也只等它, 同样不用减, 最后一个留在当前线程跑

完成计数只数 tail: 所有 tail 都结束, pipeline 就结束, 不必每个节点都加一

`analysisDagType` 再看整张图: 只有一个开头, 其余全是 link, 就判成 ALL_SERIAL, 直接一个 while 循环依次跑

交接这头的改法: 标准线程池的 commit 每次建 `packaged_task` 和 `future`. CGraph 给每个节点预先建好 `run_task_`, 在线程里直接判 CStatus, 出错才加锁写 pipeline 的状态

<DiagramSlot title="省下的调度开销有多少: CGraph 对 Taskflow 的耗时 (ns)" caption="空节点, 越低越好. 出处: 讲者的 benchmark 幻灯片, 讲者说已开源在其 GitHub, 我没复跑">
  <BarCompare data={[{ case: '32 节点纯并行, 8 线程', cgraph: 6881, taskflow: 14757 }, { case: '32 节点串行, 1 线程', cgraph: 78.8, taskflow: 8433 }, { case: '6 节点简单 DAG, 2 线程', cgraph: 1521, taskflow: 3947 }, { case: '64 节点 8×8 全连接, 8 线程', cgraph: 19683, taskflow: 20986 }]} x="case" series={[{ key: 'cgraph', label: 'CGraph' }, { key: 'taskflow', label: 'Taskflow' }]} horizontal height={300} valueLabel={(v) => v.toLocaleString('en-US')} />
</DiagramSlot>

串行那组差了 107 倍, 正是退化成循环的那条路. <Red>8×8 全连接只快 1.07 倍</Red>: 每个节点有 8 个前驱 8 个后继, 一个形状标签都用不上

<Fold title="细节: 图论算子" meta="3 条">

- 最大并行度: 线程数超过它就是浪费. 复杂图上不好算, 一位打 ACM 的同学给了团和最小独立集之间的转换解法
- 剪冗余边: B 依赖 A, C 依赖 A 和 B, 那 A 到 C 的边多余; 剪完常常变回一条链
- 判两节点能否并发: 不能并发的两个节点改同一参数可以不加锁

</Fold>

## 其余内容省流

- Mooncake (第二个 talk): coding agent 的请求大部分 token 之前读过, 把 KV cache 放进跨机共享池; 输入 token 命中率约从 11% 提到 58%. 读回来要比重算快才划算
- Mooncake 在 RL 里: 训练端按推理端的布局切好分片, 直接 RDMA 写过去, 权重更新从 53 秒降到 7 秒
- CGraph 其余: pycgraph 绑定可以和 C++ 节点混编, 数据互通不做类型转换; 讲者在试让 AI 先生成节点, 再用 CGraph 拼成大项目
- cinatra (第四个 talk): HTTP 头默认上限 100 改 16; pipeline 分支挪进子协程, 协程帧内存降 24%; 乐观写在 4K 以下才划算
- cinatra 还用 memchr 批量找 `\r\n\r\n`, 从 826 ns 降到 70 ns; 大模型的流式输出用一行 SSE 客户端接

## 放到我的项目里

<Apply tiers={['unified diff 加报告', '行号写死的页面', '一个 pending review', '相对基线重画']} items={[{ path: 'HXLoLi/ai-docs/003-AI/005-代码审查/003-HX-AI-Review通用AI-CR方案/index.md', now: '发现进报告和 cf-admin, 没写给模型的 diff 带不带行号; 第 3 轮起只审相对上次 head 的新 diff', next: '按上面照着做一节的十二步: 先渲染器和闸门, 再结束状态和 GitHub 发布, 最后用 Transitional Diff 换掉只审新 diff 那条', from: 0, to: 3, label: 'HX-AI-Review', target: '相对基线重画' }]} />

## 什么时候不成立

<Boundary items={['审查 Agent 没有开源, 成本, 普及度和 "再没放错" 都是讲者自述', '讲者的话来自 B 站 AI 字幕, 有识别错误; 记录 review id 用的组件没听清', '标了我的推断的几处 (hunk 怎么对齐, 评论落在哪个 commit, 发布调用的顺序, 分批) 讲者没讲, review-diff.ts 只在幻灯片的两个例子上自测过, 没对真 PR 跑', 'Past discussion 靠 GitHub API 给 raw diff, 换到别的代码审查平台要另做', 'CGraph 的 benchmark 是空节点; 节点里有真活时, 调度开销的占比会小得多', '形状标签按注册时的静态图算; GMutable 和条件节点运行时改形状后怎么处理, 视频没讲, 我也没查源码']} />

## 留着查

- 视频: [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/), 依次是审查 Agent, Mooncake, CGraph, cinatra 四个 talk
- CGraph 源码 (固定提交 0f3eb78): [GDynamicEngine.cpp](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GDynamicEngine/GDynamicEngine.cpp) 的 `setup`, `afterElementRun`, `serialRunAll`; [GEngine.h](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GEngine.h#L37-L66) 的 `calcShape`; [UThreadPool.inl](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/UtilsCtrl/ThreadPool/UThreadPool.inl#L17-L26) 的 `commit`
- 本篇的实现: [review-diff.ts](./review-diff.ts), `node review-diff.ts` 跑自测, 打印本文的三段页面和发布计划
- GitHub GraphQL: [schema.graphql](https://github.com/octokit/graphql-schema/blob/main/schema.graphql) 里的 `addPullRequestReview`, `addPullRequestReviewThreadReply`, `submitPullRequestReview`, `resolveReviewThread`, `unresolveReviewThread`
- 同目录相关: [HX-AI-Review 通用 AI CR 方案](../003-HX-AI-Review通用AI-CR方案/), [Pi PR Review Agent](../001-Pi-PR-Review-Agent/)

<Recall items={[{ q: '模型输出的建议块起止行号是 118 到 120, 预览里函数签名那行被删了. 模型产生幻觉了吗?', a: <>多半没有. 建议内容是对的, 位置差一行: 它从 unified diff 的 hunk 起点数错了, 该是 119 到 121. 给它行号写死的页面, 只许按页面上的行号评注</> }, { q: '新格式里一行写成 805 +  SmallVector... , 分隔符后面那两个空格是格式加的吗?', a: <>不是, 是代码自己的缩进. 分隔符和代码之间不留空白, 否则模型要猜哪个空格属于格式</> }, { q: '模型在第二轮的表里给 Hunk (superseded) 里的 805 行发了新评注, 发布前会怎样?', a: <>校验拒掉, 作为工具错误退回模型重填. 可评注行号表只收 Hunk 和 Hunk (new) 的行, 旧版行号只给模型读</> }, { q: '再审时把 "上次审查后新 push 的 diff" 追加到缓存的上下文里, 为什么不行?', a: <>那个 diff 是相对上一版代码的, 被删的行可能是上一次 push 才加的, 模型得自己记哪行何时引入. 每轮都相对 PR 的 target 重画, 旧 hunk 标 superseded</> }, { q: '用户 force push 以后, 原来挂在某个 hunk 下的讨论串怎么办?', a: <>锚点没了, 它挪到文件这一级当 Past discussion, 贴 GitHub 给的 raw diff, 第二行硬编码提醒模型别在这里打评注; 状态和普通讨论串共用, 模型仍能 reopen</> }, { q: '用户回了三条评论, 审查 Agent 为什么不立刻逐条回?', a: <>它等 re-request review 触发一整轮. 模型在结束状态里一次给出全部回复和要关, 要重开的 id, 服务代码建 pending review 一次发出, resolve 放在 Submit 之后</> }, { q: 'HX-AI-Review 接这套时, 结论为什么不用 REQUEST_CHANGES?', a: <>它的 K1 规定 AI 发现恒为 Warning, 不阻塞合并. 所以只发 APPROVE 或 COMMENT, 覆盖不足时强制 COMMENT</> }, { q: 'CGraph 里 B 依赖 A, C 依赖 A 和 B, B 跑完要不要对 C 做原子减一?', a: <>要. C 有两个前驱, B 是 NORMAL, 按依赖计数走. 只有唯一后继且后继只有它一个前驱时 (LINKABLE) 才直接在当前线程接着跑. 剪掉 A 到 C 的冗余边后才变成一条链</> }, { q: '64 个节点 8×8 全连接, CGraph 为什么只比 Taskflow 快 7%?', a: <>每个节点都有 8 个前驱 8 个后继, 没有 link 和 root 可标, 每步都得原子减一并投递线程池, 省下的只有线程池交接那一点</> }]} />
