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
- Diff 视图: 行号写进 diff, 评注只能落在图上有的行号
- 再次审查: 每轮都相对 PR 基线重画, 旧 hunk 标 superseded
- 追问: 回复, resolve, reopen 都是结束状态的一份输出, 攒齐一次发
- 收敛: 讨论串在上下文里, 不限制新意见也会走向 approve
- CGraph 编排: 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务
- CGraph 调度: init 时标好形状, 纯串行退化成一个循环, 比 Taskflow 快 107 倍
- 其余省流: Mooncake 的跨机 KV cache 池, cinatra 的几处小改动

![两边都是先算结构再执行: 审查 Agent 的一轮, CGraph 的一次 process ##w1000##](./overview.drawio.svg)

来源是 B 站录播 [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/) (2:46:30, 四个 talk), 时间点按 B 站 AI 字幕标, 截图取自同一视频. CGraph 的实现另外对过源码, 固定在提交 [0f3eb78](https://github.com/ChunelFeng/CGraph/tree/0f3eb7821a9b06ee1d5f25d3445eb13114d84455)

## 结构交给代码提前算好, 模型和调度器只做判断

两个 talk 解决的是不同的问题, 落点却一样: 能算出来的东西不留给执行方去推

| | 谁提前算 | 算好了什么 | 执行方还剩什么 |
| --- | --- | --- | --- |
| 审查 Agent | 工作流外的服务代码 | 带行号的 diff, 挂在 hunk 上的讨论串, 新旧 hunk 的替代关系 | 判断哪里有问题, 回什么, 哪个讨论串该关 |
| CGraph | pipeline 的 init | 每个节点的形状, 整张图是串行, 并行还是一般 DAG | 跑节点的 run, 按形状决定下一步 |

审查 Agent 的另一半也是这样分的: 状态机最后只输出一个数据结构, 发评注, 回复, approve 都由状态机外的代码去做 ([00:08:33](https://www.bilibili.com/video/BV1QyULzMEDe/?t=513))

## 行号写进 diff, 评注只能落在图上有的行号

<Takeaway>模型拿到的 diff 每行都带新文件的行号, 删掉的行没有行号. 提示词只许它按图上出现的行号发评注, 建议块从此没再放错</Takeaway>

<AnalogyCard part="重新设计的 diff" like="GitHub 网页上 Files changed 的行号栏" same="每行旁边就是改后的行号, 评注直接挂在那一行" diff="给模型的是纯文本, 分隔符紧贴代码, 不留需要它去猜的空白" />

GitHub 的建议块 (suggestion block) 能让作者一键合并评注里的改法. Agent 也学会了发它, 结果偶尔 "驴头不对马嘴" ([00:13:35](https://www.bilibili.com/video/BV1QyULzMEDe/?t=815))

![建议块错一行时长什么样: 本该盖 R119 到 R120, 发到了 R118 到 R120 ##w900##](./cr-suggestion-misplaced.jpg)

右边的预览里, `issptab(CHAR_T ch)` 那行被建议块盖掉了. 不细看会以为是模型幻觉, 其实只是位置错了一行 (截图 [00:14:40](https://www.bilibili.com/video/BV1QyULzMEDe/?t=880))

朴素做法是把 unified diff 交给模型, 让它在输出里填起止行号. 行内评注确实要新文件的起止行号 ([00:15:06](https://www.bilibili.com/video/BV1QyULzMEDe/?t=906))

坏在 unified diff 只给每个 hunk 的起点, 中间的行号要自己数

![unified diff 里, return 那行是新文件第几行? ##w900##](./cr-which-line.jpg)

答案是 120: 从 `+114` 往下数, 空行和 `*/` 也算. 人在网页上用鼠标选行, 不用数; 要数行号的只有拿到纯文本 diff 的模型 ([00:17:07](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1027))

修法是弃用 unified diff. 先用现成的解析器拆成 PatchSet, 文件, hunk, 再写一个生成器输出新格式 ([00:18:16](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1096))

![重新设计的 diff: 行号写死, 删行用 .... 占位, @@@@ 和行号列一样宽 ##w900##](./cr-new-diff.jpg)

新格式的几条规矩都在图里

- 文件头写 Modifying, Adding, Deleting, Renaming, 不再是 `/dev/null`
- 三种分隔符: `|` 不动, `+` 新增, `-` 删除; 删除行用 `....` 占位
- `@@` 不再固定两个, 而是和行号列一样宽, 为了对齐
- 分隔符和代码之间不留空白. 讲者最初留了空格, 模型就要推断这个空格和缩进的空格有什么区别 ([00:20:43](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1243))

<Gold>评注只能落在图上有行号的行</Gold>, 删掉的行自然评不上. 讲者说这个 bug 的意义超过它本身: 它让团队把 diff 当成给模型看的界面来设计, 后面的再次审查就建在这上面 ([00:21:22](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1282))

<Fold title="细节: 为什么是补丁加工具, 不是把仓库 checkout 下来" meta="3 条">

- 只看补丁会撞上 Missing import: import 在文件开头没改, 补丁只带前后三行, Agent 就报缺 import ([00:10:11](https://www.bilibili.com/video/BV1QyULzMEDe/?t=611))
- checkout 整个仓库给通用 Agent 看, 预算会失控, 还不知道它有没有把补丁从头看到尾. 讲者选了补丁加工具: 像 GitHub 上点开折叠的那个按钮, 工具只补看代码 ([00:11:36](https://www.bilibili.com/video/BV1QyULzMEDe/?t=696))
- 不给 shell. 讲者说 Google 的模型有 tools 变体, 不会主动用 bash, 别家没有; 一开始就不给 bash, 换模型时行为就不会变 ([00:12:43](https://www.bilibili.com/video/BV1QyULzMEDe/?t=763)) <Unsure />

</Fold>

## 每轮都相对 PR 基线重画, 旧 hunk 标 superseded

<Takeaway>再审时不给模型 "两次 push 之间的 diff". 新旧两版都相对 PR 的 target 画出来, 同一处的旧 hunk 标 superseded, 新的标 new, 讨论串插在中间</Takeaway>

<AnalogyCard part="Transitional Diff" like="C++ 标准库 issue 页上的 Previous resolution [SUPERSEDED]" same="新旧方案并排, 都写成相对同一份标准的改法" diff="每个 hunk 下的讨论串也一起渲染进去, 丢了锚点的单独放" />

用户能回复以后, 就要有第二轮. 常规思路是开 context caching, 保留上一轮的状态, 把两次审查之间的新改动接在后面, 上下文太长再自动压缩 ([00:23:50](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1430))

这条路的坑在于缓存的上下文不能改, 再审却要推翻之前的判断. 新改动只能写成 "在上一版代码上的 diff"

![两个 diff 之间的 diff: 被删的那行, 是第一次 push 才加进来的 ##w900##](./cr-diff-of-diff.jpg)

单看这个 hunk, 人也说不出某行是哪次引入的. 模型得自己记账, push 次数越多中间状态越乱 ([00:24:21](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1461))

按 commit 看也一样. 讲者的建议是最好别看 commit: 中间 commit 会互相抵消, 互相覆盖 ([00:25:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1500))

修法是只记相对基线的修改, 两版都以 PR 自己的 target 为基线 ([00:26:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1560))

实现上, 记下同一 PR 每次审查的 GitHub review id, 以上次机器人看过的 commit 为锚点, 新旧 hunk 并排, 讨论串插在合适的位置 ([00:27:17](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1637))

字幕里 "用什么记录 review id" 识别成了 "ERROA" <Unsure />

![格式化修改变迁: 第二次 follow-up 改了这一段, 旧 hunk 和新 hunk 中间夹着讨论串 ##w900##](./cr-transitional.jpg)

hunk 分三类: 两版里都没动的是 `Hunk`, 被替代的是 `Hunk (superseded)`, 替代它的是 `Hunk (new)`. 它们是替代关系不是叠加, 只看最新一版也读得通 ([00:29:40](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1780))

结果是上下文不随审查次数增长: 每次重新审查大约消耗 diff 大小两倍的 context, 全是一次性的, 不用缓存也不用压缩 ([00:32:36](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1956))

<Fold title="细节: Transitional Diff 的数据结构" meta="2 条">

- 在解析器的 PatchSet, 文件, hunk 上扩一层: 文件下面挂 Variants, 有 Hunk 和 Discussion 两种; 锚点丢了的放进文件级的 Past Discussion, 带 raw diff 和评论 ([00:27:42](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1662))
- 只拼 `Hunk` 和 `Hunk (new)` 得到新版, 只拼 `Hunk` 和 `Hunk (superseded)` 得到旧版

</Fold>

## 回复, resolve, reopen 都是结束状态的一份输出, 攒齐一次发

<Takeaway>不做 "你回一句, AI 回一句". 用户按 re-request review 触发完整的一轮, 模型在结束状态里一次给出所有回复, 要关和要重开的讨论串 id, 服务代码建一个 pending review 一次发出去</Takeaway>

<AnalogyCard part="追问交互" like="人工 review 时的 Start a review" same="评注和回复先攒着, 最后一次 Submit, 作者只收到一封通知" diff="模型每轮从零读一份渲染好的页面, 能把已经 resolved 的讨论串重新打开" />

试点后最广泛的反馈是 "我能不能回复 AI 的评注". 没有互动时, 第二轮 AI 的注意力不在已解决的问题上, 会找别的更不重要的问题, 用户对 approve 没有预期 ([00:22:03](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1323))

用户有多想跟 AI 说话: 回复功能上线后有一阵, AI 还不能用工具看网页, 就有人在回复里贴 URL ([00:22:41](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1361))

第一反应是做成聊天机器人, 每条回复立刻回一条. 讲者说不需要: 代码审查平台本来就有 "发起再次审查" 的事件 ([00:23:12](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1392))

GitHub 上是 PR 页的 re-request review 按钮, 按下给 reviewer 发邮件, 同时触发 Actions 里的工作流

幻灯片上还列了 Swarm 和 Phabricator 的对应做法 ([00:23:20](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1400))

剩下的活都在渲染和输出两头. 讨论串分两种: 挂在 hunk 上的 Discussion, 和锚点丢了的 Past discussion (rebase 或 force push 造成) ([00:28:20](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1700))

![失去锚点的讨论串: 放在文件这一级, 贴 raw diff, 第一行高亮提醒别在这里打评注 ##w900##](./cr-past-discussion.jpg)

图里的四条规矩

- 第一行取代文件头, 写明 marked resolved 和 "old hunk, baseline lost track"
- 高亮的那一行是硬编码的, 提醒模型别在上面打 inline comment
- 讨论串的状态 (无, marked resolved, collapsed) 和 Discussion 共用, 所以模型能重新打开它
- raw diff 由 GitHub API 提供, 故意不转成带行号的格式 ([00:30:31](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1831))

输出这头只扩状态机的结束状态. 原来是全部 inline comments, 总结性的 comment body 和 approve / reject

现在再加三项: 针对各讨论串的回复, 要 mark resolved 的 id, 要 reopen 的 id ([00:31:03](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1863))

最后服务代码用 GitHub GraphQL API 建一个 pending review, 一次性发出全部 inline comments 和回复 ([00:32:01](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1921)). <Red>模型从不直接调 GitHub, 它只填一张表</Red>

## 讨论串在上下文里, 不限制新意见也会走向 approve

<Takeaway>上了互动以后, Agent 能判断一次修改有没有解决之前的评注, 也会读用户的回复并用工具核实. 不限制它提新意见, PR 也能很快收敛到 approve</Takeaway>

<AnalogyCard part="人工介入后的再审" like="人类 reviewer 的第二轮" same="先翻上次的评注, 看作者改了还是回了理由, 再看新改动" diff="Agent 不记得上一轮, 记忆全在渲染出来的讨论串里; 讨论串丢了锚点, 也还在文件级挂着" />

收敛前的样子上一节说过: 第二轮会冒出一批更不重要的问题. 顺手的修法是限制第二轮只看上次的问题, 或者干脆不许提新意见

讲者没这么做, 原话是 "在不限制 agent 提出新意见的前提下" ([00:33:31](https://www.bilibili.com/video/BV1QyULzMEDe/?t=2011)). 限制了, 新 push 引入的问题就漏了 (这一句是我的推断)

收敛靠的是 Agent 读得到人做了什么. 幻灯片 "接纳程度" 列了四条 ([00:33:02](https://www.bilibili.com/video/BV1QyULzMEDe/?t=1982))

- Agent 能理解一次修改是否 resolve 了之前的评注
- 用户两次审查之间只改不回, 它看新 hunk; 只回不改, 它读回复, 并用工具验证用户给的 new information
- 新意见照提, PR 仍然向 approve 收敛
- 用户理解了: 只要认真对待 AI 的评注, 就会最终 approve

结果是这个 Agent 在讲者所在 division 的数百个代码库里很快普及 ([00:33:48](https://www.bilibili.com/video/BV1QyULzMEDe/?t=2028)). 讲者的总结只有一句: 先想明白问题在哪, 不要从已知的解决方案倒推

## 依赖, 参数和错误都登记在 pipeline 上, 节点只写业务

<Takeaway>CGraph 的节点是 GNode 子类, init, run, destroy 都返回 CStatus. 注册时双向记下前驱和后继, 参数按 key 放进 pipeline 共享的参数管理器</Takeaway>

<AnalogyCard part="CGraph 的编排" like="Taskflow" same="都是 C++ 里建 DAG: 无依赖的节点先进线程池, 依赖跑完再跑后继" diff="Taskflow 的任务是 lambda, 原生不给参数传递和返回状态; CGraph 把这两样做进了 pipeline" />

讲者拿 Taskflow 对照: 建四个 lambda, `A.precede(B, C)`, `D.succeed(B, C)`, 一个 ABCD 的 DAG 就好了 ([01:20:20](https://www.bilibili.com/video/BV1QyULzMEDe/?t=4820))

写业务时它不够用. 往文件写几句话, 天然分打开 fd, 写入, 关 fd 三段, 用一个 lambda 不好表达 ([01:21:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=4860))

B, C 依赖 A, 多半是因为要用 A 算出的值, Taskflow 原生没有传值的接口. 任务也可能失败, 上游要拿到结果才知道流程是否 OK ([01:22:35](https://www.bilibili.com/video/BV1QyULzMEDe/?t=4955))

CGraph 的回答是三样. 节点分 init, run, destroy 三个函数; 都返回 CStatus, 出错就结束整个 pipeline

错误由 process 返回, 上游知道哪个节点出了什么错; 第三样是跨节点传参 ([01:23:45](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5025))

编排能力从简单 DAG 一直到条件分支

![CGraph 能编排的形状: 子图, 子图嵌套子图, 条件选择 ##w900##](./dag-orchestration.jpg)

条件节点做 M 选 1 (按得分挑一个跑) 和 M 选 N (超过 60 分的都跑). 再往上是 GMutable: 按前置节点的结果, 在同一个子图里切换执行形状 ([01:26:03](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5163))

讲者说这正合 Agent 的需求: 本地十个工具, 先在 node A 里分析请求, 再决定开哪几个节点, 怎么组合 ([01:27:50](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5270))

调度本身只有两件事, 讲者用简化版 CGraph-lite 演示

![从依赖注册到任务执行: 注册时双向记录, 执行时依赖数归零入队 ##w1000##](./dag-register-run.jpg)

注册时, 节点在 `dependence_` 里记前驱, 前驱在 `run_before_` 里记它, 再把 `left_depend_` 设为前驱数 ([01:36:26](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5786))

执行时, 前驱为空的节点进线程池; 每个节点跑完, 把后继的 `left_depend_` 原子减一, 归零的入队. 完成数等于节点数时 pipeline 结束 ([01:37:09](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5829))

参数也挂在 pipeline 上. 注册时把 pipeline 的参数管理器指针注入每个节点, 同一个 key 拿到同一块地址 ([01:39:40](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5980))

B 和 C 并发对同一个参数 `i++` 会出数据竞争, 所以读写都包在 `CGRAPH_PARAM_READ_CODE_BLOCK` 一类的宏里, 进互斥区 ([01:41:44](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6104))

<Fold title="细节: 多轮参数, 最长链路, 存图" meta="4 条">

- 一个 pipeline 可以 process 多轮. 参数的 reset 切面决定值是带进下一轮, 还是每轮清零 ([01:29:30](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5370))
- 一键 dump 成 graphviz 结构; perf 给出每个节点耗时和最长链路, 比火焰图多一种优化手段: 把长链路上的活挪到别的分支并行 ([01:30:50](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5450))
- 存图不用 JSON 或 protobuf: 不想引三方库, 用静态反射自定义了一套二进制编码, 子图, 条件和在线参数都能存下来 ([01:31:50](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5510))
- 出错后的回滚只支持从头再跑; 单个节点想跑到成功为止, 可以用节点上的重试钩子 ([02:07:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=7620)) <Unsure />

</Fold>

## init 时标好形状, 纯串行退化成一个循环

<Takeaway>上一节的依赖计数是一般情况. CGraph 在 init 时把每个节点标成 link, root, tail 或普通, 运行时照形状走: 能在当前线程接着跑的不进线程池, 不用数的不数</Takeaway>

<AnalogyCard part="形状分析" like="编译器先做静态分析再生成代码" same="运行前看一遍整张图, 能确定的事不留到运行时" diff="不改任何执行顺序, 只省掉顺序已经确定处的原子减一和线程池投递" />

讲者说优化 DAG 引擎有三个方向: 线程池本身, 图的解读, 两者的交接 ([01:42:30](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6150))

只换线程池是朴素做法. 讲者的线程池实测约是简单线程池的两倍, 但这节不讲它

开销还在每个节点都走一遍 "减计数, 投递, 唤醒". 最极端的是 32 个节点串成一条链, 每一步都要进一次线程池 ([01:47:30](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6450))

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

`analysisDagType` 再看整张图: 只有一个开头, 其余全是 link, 就判成 ALL_SERIAL, 直接一个 while 循环依次跑 ([01:47:37](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6457))

交接这头的改法: 标准线程池的 commit 每次建 `packaged_task` 和 `future`. CGraph 给每个节点预先建好 `run_task_`, 在线程里直接判 CStatus, 出错才加锁写 pipeline 的状态 ([01:49:21](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6561))

<DiagramSlot title="省下的调度开销有多少: CGraph 对 Taskflow 的耗时 (ns)" caption="空节点, 越低越好. 出处: 讲者的 benchmark 幻灯片 (01:53:45), 讲者说已开源在其 GitHub, 我没复跑">
  <BarCompare data={[{ case: '32 节点纯并行, 8 线程', cgraph: 6881, taskflow: 14757 }, { case: '32 节点串行, 1 线程', cgraph: 78.8, taskflow: 8433 }, { case: '6 节点简单 DAG, 2 线程', cgraph: 1521, taskflow: 3947 }, { case: '64 节点 8×8 全连接, 8 线程', cgraph: 19683, taskflow: 20986 }]} x="case" series={[{ key: 'cgraph', label: 'CGraph' }, { key: 'taskflow', label: 'Taskflow' }]} horizontal height={300} valueLabel={(v) => v.toLocaleString('en-US')} />
</DiagramSlot>

串行那组差了 107 倍, 正是退化成循环的那条路. <Red>8×8 全连接只快 1.07 倍</Red>: 每个节点有 8 个前驱 8 个后继, 一个形状标签都用不上

<Fold title="细节: 图论算子" meta="3 条">

- 最大并行度: 线程数超过它就是浪费. 复杂图上不好算, 一位打 ACM 的同学给了团和最小独立集之间的转换解法 ([01:55:40](https://www.bilibili.com/video/BV1QyULzMEDe/?t=6940))
- 剪冗余边: B 依赖 A, C 依赖 A 和 B, 那 A 到 C 的边多余; 剪完常常变回一条链 ([01:57:58](https://www.bilibili.com/video/BV1QyULzMEDe/?t=7078))
- 判两节点能否并发: 不能并发的两个节点改同一参数可以不加锁 ([01:58:20](https://www.bilibili.com/video/BV1QyULzMEDe/?t=7100))

</Fold>

## 其余内容省流

- 为什么自建审查 Agent: 一次 20 到 40 美分, 讲者说 Copilot 深度审查约 40 美分到 2 美元; 能换模型, 能避开和 SonarQube (字幕作 sa cube) 一类现有 CI 重复的检查 ([00:01:21](https://www.bilibili.com/video/BV1QyULzMEDe/?t=81))
- 搭审查 Agent 要三样: LangGraph 一类工作流, 框架内嵌的工具调用 (不是 MCP), Langfuse 一类跟踪框架; 状态机写成不改外部世界的函数式, 方便对同一输入反复试 ([00:04:51](https://www.bilibili.com/video/BV1QyULzMEDe/?t=291))
- Mooncake (第二个 talk): coding agent 的请求大部分 token 之前读过, 把 KV cache 放进跨机共享池; 输入 token 命中率约从 11% 提到 58%. 读回来要比重算快才划算 ([00:38:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=2280))
- Mooncake 在 RL 里: 训练端按推理端的布局切好分片, 直接 RDMA 写过去, 权重更新从 53 秒降到 7 秒 ([01:10:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=4200))
- CGraph 其余: pycgraph 绑定可以和 C++ 节点混编, 数据互通不做类型转换; 讲者在试让 AI 先生成节点, 再用 CGraph 拼成大项目 ([01:33:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=5580))
- cinatra (第四个 talk): HTTP 头默认上限 100 改 16; pipeline 分支挪进子协程, 协程帧内存降 24%; 乐观写在 4K 以下才划算 ([02:24:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=8640))
- cinatra 还用 memchr 批量找 `\r\n\r\n`, 从 826 ns 降到 70 ns; 大模型的流式输出用一行 SSE 客户端接 ([02:35:00](https://www.bilibili.com/video/BV1QyULzMEDe/?t=9300))

## 放到我的项目里

<Apply tiers={['unified diff', '行号写死的 diff', '相对基线重画']} items={[{ path: 'HXLoLi/ai-docs/003-AI/005-代码审查/003-HX-AI-Review通用AI-CR方案/index.md', now: '规格只写审查对象是 diff 的新增行, 没写给模型的 diff 带不带新文件行号, 也没有再审', next: '评注要落到行上时, 先换成行号写死, 删行无号的格式; 要支持回复再加 superseded / new 两类 hunk', from: 0, to: 1, label: 'HX-AI-Review', target: '行号写死的 diff' }]} />

## 什么时候不成立

<Boundary items={['审查 Agent 没有开源, 成本, 普及度和 "再没放错" 都是讲者自述', '时间点来自 B 站 AI 字幕, 有识别错误; 记录 review id 用的组件没听清', '录播是私有视频, 文中的时间点链接只有能看这个视频的人打得开', 'Past discussion 靠 GitHub API 给 raw diff, 换到别的代码审查平台要另做', 'CGraph 的 benchmark 是空节点; 节点里有真活时, 调度开销的占比会小得多', '形状标签按注册时的静态图算; GMutable 和条件节点运行时改形状后怎么处理, 视频没讲, 我也没查源码']} />

## 留着查

- 视频: [BV1QyULzMEDe](https://www.bilibili.com/video/BV1QyULzMEDe/), 审查 Agent 在 00:00 到 00:35, Mooncake 00:38 到 01:15, CGraph 01:16 到 02:11, cinatra 02:20 到 02:42
- CGraph 源码 (固定提交 0f3eb78): [GDynamicEngine.cpp](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GDynamicEngine/GDynamicEngine.cpp) 的 `setup`, `afterElementRun`, `serialRunAll`; [GEngine.h](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/GraphCtrl/GraphElement/_GEngine/GEngine.h#L37-L66) 的 `calcShape`; [UThreadPool.inl](https://github.com/ChunelFeng/CGraph/blob/0f3eb7821a9b06ee1d5f25d3445eb13114d84455/src/UtilsCtrl/ThreadPool/UThreadPool.inl#L17-L26) 的 `commit`
- 同目录相关: [HX-AI-Review 通用 AI CR 方案](../003-HX-AI-Review通用AI-CR方案/)

<Recall items={[{ q: '模型输出的建议块起止行号是 118 到 120, 预览里函数签名那行被删了. 模型产生幻觉了吗?', a: <>多半没有. 建议内容是对的, 只是位置差一行: 它从 unified diff 的 hunk 起点数行号数错了. 给它行号写死的 diff, 只许按图上的行号评注</> }, { q: '再审时把 "上次审查后新 push 的 diff" 追加到缓存的上下文里, 为什么不行?', a: <>那个 diff 是相对上一版代码的, 被删的行可能是上一次 push 才加的, 模型得自己记哪行何时引入. 每轮都相对 PR 的 target 重画, 旧 hunk 标 superseded</> }, { q: '用户 force push 以后, 原来挂在某个 hunk 下的讨论串怎么办?', a: <>锚点没了, 它挪到文件这一级当 Past discussion, 贴 GitHub 给的 raw diff, 第一行硬编码提醒模型别在这里打评注; 状态和普通讨论串共用, 模型仍能 reopen</> }, { q: '用户回了三条评论, 审查 Agent 为什么不立刻逐条回?', a: <>它等 re-request review 触发一整轮. 模型在结束状态里一次给出全部回复和要关, 要重开的 id, 服务代码建 pending review 一次发出</> }, { q: '用户只回了一句 "这个 API 在 v2 已经废弃" 没改代码, 下一轮 Agent 怎么处理?', a: <>讨论串在渲染的页面里, Agent 读得到这条回复, 会用工具核实这条 new information, 再决定 resolve 还是继续追问</> }, { q: 'CGraph 里 B 依赖 A, C 依赖 A 和 B, B 跑完要不要对 C 做原子减一?', a: <>要. C 有两个前驱, B 是 NORMAL, 按依赖计数走. 只有唯一后继且后继只有它一个前驱时 (LINKABLE) 才直接在当前线程接着跑. 剪掉 A 到 C 的冗余边后才变成一条链</> }, { q: '64 个节点 8×8 全连接, CGraph 为什么只比 Taskflow 快 7%?', a: <>每个节点都有 8 个前驱 8 个后继, 没有 link 和 root 可标, 每步都得原子减一并投递线程池, 省下的只有线程池交接那一点</> }]} />
