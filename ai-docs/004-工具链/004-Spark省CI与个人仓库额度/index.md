---
hxid: "hx-7968f26f"
title: "Spark 也要省 CI: Actions 的账记在谁头上, 个人仓库能抄哪几招"
created_at: "2026-12-13"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["CI", "GitHub Actions"]
mdx:
  format: mdx
---

# Spark 也要省 CI: Actions 的账记在谁头上, 个人仓库能抄哪几招

<Hook scene="12 月 9 日起, 我博客的 CDN 同步 PR 一个都没自动合并, 全是 startup_failure. 原因是 GitHub 在公开仓库默认封掉了 pull_request_target. 同一周, 码农高天发视频, 说 Spark 每周 25 万分钟的 CI 上限都不够用" question="Spark 这么大的项目都在抠 CI 分钟, 我的个人仓库要不要抠? 抠的又是什么?" answer={<>公开仓库用标准 runner 不花钱, 要抠的是排队和并发; 私有仓库才在花每月 $12 的额度. </>} lead="先用一句话说清这笔账:" />

<Takeaway label="一句话">省 CI 只有两条路: 换个账本跑, 或者少跑. Spark 两条都走了, 个人仓库多半只需要第二条</Takeaway>

各节的结论先列在这里, 扫一遍就知道全篇

- 账记在谁头上: 仓库主人; 公开仓库的标准 runner 不扣钱
- Spark 超在哪: 一周 31.8 万分钟, 九成多花在合入后和定时构建
- fork 里跑 PR: 测试记在贡献者的账上, 上游只回填状态
- 合入后抽样: 十个提交跑一次, 漏掉的交给定时构建
- 个人公开仓库: 不花钱, 卡在并发和重复触发
- 个人私有仓库: 每月 \$12, 一个卡死的 macOS job 就能用光
- 自建组织: 另开一本账, 只给组织名下的仓库用
- 对照: 个人仓库先抄去重, 超时, 跳过和夜间全量

下面这张图就是全篇的账本: 左边一列是 fork, 右边一列是上游, 往下看一次 run 最后扣的是什么

![一次 run 记在谁的账上: fork 和上游两条路 ##w640##](./overview.drawio.svg)

起因是码农高天 2026-12-12 的视频 [25万分钟都不够? Spark这么大的项目也要省CI?](https://www.bilibili.com/video/BV1VpyczpEru/) (10:58). B 站字幕要登录才能取, 我没拿到, 所以下面不转述视频内容

机制和数字来自 ASF 的政策页, Spark 的 PR 和源码, 以及 GitHub 文档. Spark 源码固定在提交 [9cdb531](https://github.com/apache/spark/tree/9cdb531421c5b6ce34f863d4445cf932cef7b1fa), 全部在 2026-12-13 读过

## 账记在仓库主人头上, 一个账户一本账

<Takeaway>workflow 跑在哪个仓库, 就扣那个仓库主人的额度, 和谁点的按钮无关. 公开仓库的标准 runner 不扣额度, 私有仓库按分钟换算成美元扣</Takeaway>

谁触发都一样: 有写权限的人都能跑 Actions, 费用都算仓库主人的 ([GitHub Actions billing](https://docs.github.com/en/billing/concepts/product-billing/github-actions))

账单按账户分开, 个人账户, 组织, 企业各有账期和付款方式 ([How GitHub billing works](https://docs.github.com/en/billing/get-started/how-billing-works)). 判断一次 run 花谁的钱, 只问两件事: 在哪个仓库跑; 那个仓库公开还是私有

公开仓库的标准 runner, Pages 和 Dependabot 都免费; 自托管 runner 也不扣额度. 大规格 runner (larger runners) 在公开仓库照样收费

Spark 的仓库是公开的, 按 GitHub 的规则它不花钱. 卡住它的是 ASF 在 GitHub 之上加的一层

全基金会的项目共用一批 runner. 每个项目<Gold>每周平均不超过 25 万分钟</Gold>; 每个 workflow 同时不超过 20 个 job ([ASF GitHub Actions Policy](https://infra.apache.org/github-actions-policy.html))

## Spark 超在合入后和定时构建: 一周 31.8 万分钟对 25 万

<Takeaway>2026-10-26 那一周, Spark 用了 318,197 分钟, 比上限多 27%. PR 的测试早已不在上游跑, 超出来的是合入后的构建和定时构建</Takeaway>

<AnalogyCard part="ASF 的项目上限" like="合租房共用的热水器" same="热水是大家的, 一个人洗太久, 后面的人只能等" diff="按每周总时长和同时开几个龙头算; 长期超用, Infra 会收回这个项目的 Actions 权限" />

2026-10-23, ASF Infra 给 Spark 发了一封 "URGENT ACTION NEEDED" 邮件. Spark 上周的 runner 消耗排进前五, 而 runner 几乎一直 100% 占满

别的项目的 CI 因此很难按时起跑 ([邮件](https://lists.apache.org/thread/hd37q556l5210lyx4b638tltc9cxwdrj))

第一反应是在矩阵上写 `max-parallel: 20`, 正好卡在 ASF 的上限上

可 Spark 的几个矩阵只有 10 到 12 条腿, 20 根本限不住

而且它各管各的矩阵, 一个 run 加起来照样冲到 25 到 30 个 job. Infra 在同一封邮件里附了一组用 Claude 生成, 未经审核的建议, 其中一条是在上游把它压到 6 左右

先看分钟花在哪. 下面是 Spark 维护者用公开 API 重建的那一周

<DiagramSlot title="那一周的 31.8 万分钟花在哪 (分钟)" caption="口径: 2026-10-26 到 11-01 (UTC), 用公开 Actions API 重建, 含重跑, 不含贡献者 fork 里跑的 CI. 出处: apache/spark#60045 的用量评论" >
  <BarCompare data={[{ kind: '合入后 build_main', min: 138516 }, { kind: '其它定时构建', min: 104165 }, { kind: '定时 Maven', min: 35904 }, { kind: '定时 Python', min: 30438 }, { kind: '通知与报告', min: 9173 }]} x="kind" series={[{ key: 'min', label: '分钟' }]} horizontal legend={false} height={230} valueLabel={(v) => v.toLocaleString('en-US')} />
</DiagramSlot>

定时的三类加起来约 17 万, 占 53.6%; 合入后的 push 占 43.5%. PR 的测试一分钟都不在里面, 它们早就搬到了贡献者的 fork, 下一节讲

<Fold title="细节: 五天窗口和并发" meta="3 条">

- ASF 还有第二条线: 任意连续五天不超过 216,000 分钟. 那一周的五天峰值是 247,352 ([#60045](https://github.com/apache/spark/pull/60045))
- 同一份统计里, 单个 run 同时最多 26 个 job; 一周里有 19 个 run 超过 20 个
- 高天 (Spark committer) 在 7 月写过另一组数: 最坏的几周大约是 35 万对 25 万 ([#57461 评论](https://github.com/apache/spark/pull/57461))

</Fold>

## PR 的测试搬到贡献者的 fork, 记在 fork 主人的账上

<Takeaway>Spark 的主构建只监听 push. 贡献者往自己 fork 的分支一推, 完整测试就在 fork 里跑, 花的是贡献者账户的额度; 上游只负责把结果挂回 PR</Takeaway>

<AnalogyCard part="fork 里跑 PR 构建" like="外卖平台让商家自己配送" same="活还是那份活, 换了谁出车, 平台的骑手 (上游的 runner) 不用排队" diff="商家说送到了, 平台没法亲眼看; fork 里的 workflow 贡献者自己能改, 上游只能有条件地信它的结果" />

只记 "账记在仓库主人头上", 容易以为 PR 是贡献者发的, 测试就记在贡献者头上. 实际上 fork 发来的 PR, `pull_request` 事件只发给上游, fork 那边一个 PR 事件都收不到 ([GitHub 文档](https://docs.github.com/en/actions/reference/workflows-and-actions/events-that-trigger-workflows#pull-request-events-for-forked-repositories))

所以用 `pull_request` 跑测试, 一律记上游的账. Spark 的 README 把这条写成了规矩: 重的 workflow 用 `on: push`, 记 fork 的账 ([README](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/.github/workflows/README.md))

![Spark 的 PR 构建: fork 里跑, 上游定时回填状态 ##w640##](./fork-flow.drawio.svg)

这套做法 2021 年 4 月就有了 ([SPARK-35048, #32092](https://github.com/apache/spark/pull/32092)). 现在的 [build_main.yml](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/.github/workflows/build_main.yml) 只写 `on: push`; fork 的 master 不跑, 因为点 "Sync fork" 也会触发一次完整构建

fork 里的构建先检出 apache/spark, 再把 fork 分支 squash 合进来; 测的是合并后的结果 ([checkout-and-sync](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/.github/actions/checkout-and-sync/action.yml))

README 自己列了代价: 丢掉上游上下文, 稳定的合并引用和 PR 元数据. 另外 fork 默认不开 Actions, 贡献者得先去打开

回填状态这一步 2026-11 改过. 原来的 notify_test_workflow 监听 `pull_request_target`, PR 一更新就去找 fork 的 run

ASF 从 2026-11 起停用这个触发器. [SPARK-60578](https://github.com/apache/spark/commit/6a02fc4e8e5c9c34cfdf01b31fefcf84589a2298) 把它换成每 10 分钟扫一次; 另外每 4 小时全量扫一次 ([update_build_status.yml](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/.github/workflows/update_build_status.yml))

我的博客撞上的是同一件事. CDN 同步 PR 来自本仓库分支, 改成 `pull_request` 就恢复了 ([#259](https://github.com/HengXin666/HXLoLi/pull/259)); 友链 PR 来自 fork, 改成只读的 `pull_request` 校验, 再用 `workflow_run` 合并 ([#261](https://github.com/HengXin666/HXLoLi/pull/261))

<Fold title="细节: fork 里的结果凭什么可信" meta="2 条">

- ASF 的优化指南给 Airflow 定的规矩: PR 没改 `.github/` 和 CI 脚本时, fork 里的通过才算数; 改了就留在 draft, 等维护者打标签跑项目自己的 CI ([GitHub Actions optimization](https://infra.apache.org/github-actions-optimization.html))
- 同一份指南把这招标为实验, Airflow 预计能省下约 40% 的共用 runner

</Fold>

## 合入后十个提交跑一次, 漏掉的交给定时构建

<Takeaway>master 每合入一个提交本来都要跑一遍完整构建. 现在合并脚本只放行每第十个, 其余九个带上 skip-checks trailer, 按那一周估算能省约 8.5 万分钟</Takeaway>

<AnalogyCard part="合入后抽样" like="超市进货抽检" same="不是每箱都开, 抽到的那箱查得一样细" diff="没抽到的箱子不算免检, 留给下一次整批复查; 贴了 do-not-skip-ci 标签的 PR 一定开箱" />

那一周 master 合入后的 build_main 用了 94,610 分钟, 占全周 29.7%, 是单项最大的一块 ([#60045](https://github.com/apache/spark/pull/60045))

干脆全关掉行不行? PR 在 fork 里测过了. 可合入后的构建确实在抓东西. 7 月的统计里, master 合入后的 build_main 跑完 503 次, 失败 62 次 ([#57461](https://github.com/apache/spark/pull/57461)). 全关就看不到这些

SPARK-60834 选了抽样. 下面是按那一周的数据估的每周分钟数

<DiagramSlot title="合入后几个提交跑一次, 才回到 25 万以内 (每周分钟)" hint="竖线是 25 万上限; 超线的行, 右边的百分比是上限占实际用量的比例" caption="估算口径: 按 master build_main 的分钟数等比缩放, 假设一次 push 一个提交, 不含抽样检查自身的开销; 每次都跑一行是实测. 出处: #60045 的评论" >
  <Bullet rangeLabels={['超线', '贴线', '有余量']} items={[{ label: '每次都跑', value: 318197, target: 250000, better: 'lower', ranges: [250000, 290000], max: 330000 }, { label: '每 3 个', value: 255124, target: 250000, better: 'lower', ranges: [250000, 290000], max: 330000 }, { label: '每 4 个', value: 247240, target: 250000, better: 'lower', ranges: [250000, 290000], max: 330000 }, { label: '每 5 个', value: 242509, target: 250000, better: 'lower', ranges: [250000, 290000], max: 330000 }, { label: '每 10 个', value: 233048, target: 250000, better: 'lower', ranges: [250000, 290000], max: 330000 }]} />
</DiagramSlot>

每 3 个跑一次还超 5,124; 每 10 个才留出约 1.7 万分钟余量. 最早的实现在 workflow 里数 `git rev-list --count HEAD`, 现在改由 [merge_spark_pr.py](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/dev/merge_spark_pr.py#L175-L184) 合并时直接写 trailer

兜底的是定时构建, 比如 Java 21, Java 25 和非 ANSI 构建每两天一次. <Red>抽样只减次数, 不给并发封顶</Red>, 那 19 个超 20 个 job 的 run 还得另修

降频也不止这一处

- pyspark-pandas 只在 PR 构建和每日构建里跑 ([#46367](https://github.com/apache/spark/pull/46367))
- branch-4.0 改成每两天一次 ([#52908](https://github.com/apache/spark/pull/52908))
- README 规定定时任务错开整点, 改期的统一用第 17 分钟

<Fold title="细节: 让 AI 挑测试, 为什么没合" meta="2 条">

- [SPARK-58368 (#57461)](https://github.com/apache/spark/pull/57461) 想让 Copilot CLI 按改动挑类级别的测试, 每次合入都跑; 现在还是草稿
- 高天在下面反对: Copilot 的用量会直接记到 ASF 的账上; 漏测要做到 99.9% 有把握才行; 差距只有 35 万对 25 万, 应该先把基于规则的办法用完, 比如清理慢测试, 允许 committer 在提交里手动跳过

</Fold>

## 个人公开仓库不花钱, 卡在并发和重复触发

<Takeaway>公开仓库的标准 runner 免费, 碰不到月度额度. 限制还在: Free 计划同时最多 20 个 job (macOS 5 个), Pro 40 个, 单个 job 最长 6 小时</Takeaway>

<AnalogyCard part="公开仓库的 Actions" like="小区的免费停车场" same="停多久都不收钱" diff="车位有限, 自家的车重复停两次也占两个位, 后来的车只能在门口等" />

我博客的 CDN 同步分支上, 同一批提交的 Agent Notes Diff 在 `push` 和 `pull_request` 上各跑了一遍. 它的 workflow 写的是不带分支过滤的 `push` 加 `pull_request` ([agent-notes.yml](https://github.com/HengXin666/HXLoLi/blob/73e0b422094f31363cd36fc0b0749373b864af66/.github/workflows/agent-notes.yml))

公开仓库不要钱, 多跑一遍好像无所谓. ASF 的优化指南却把这条列成基本功: push 只留给长期分支, 否则有 PR 的分支每推一次都跑两遍

同一份指南里还有三条, 个人仓库照抄就行

- 每个 job 写 `timeout-minutes`, 卡住的 job 默认要占满 6 小时
- 用 `concurrency` 加 `cancel-in-progress` 取消同一分支上过时的 run, 我的 [documentation.yaml](https://github.com/HengXin666/HXLoLi/blob/73e0b422094f31363cd36fc0b0749373b864af66/.github/workflows/documentation.yaml) 已经这么做; ASF 建议只对 PR 取消, 发版分支的构建要跑完
- cron 避开整点: GitHub 说整点前后定时任务最容易被延迟, 负载高时还会丢 ([GitHub 文档](https://docs.github.com/en/actions/reference/workflows-and-actions/events-that-trigger-workflows#schedule))

我本机 CPU 紧, 门禁在本地只跑改到的部分, 全量交给 PR 的 CI

<Fold title="细节: 两个容易忘的限制" meta="2 条">

- 公开仓库 60 天没有任何活动, 定时 workflow 会被自动停用 ([GitHub 文档](https://docs.github.com/en/actions/reference/workflows-and-actions/events-that-trigger-workflows#schedule))
- 并发上限按计划给, 文档没写清是不是同一账户下所有仓库合计 <Unsure />

</Fold>

## 个人私有仓库: 每月 \$12, 一个卡死的 macOS job 就能用光

<Takeaway>2026-10-28 起, 月度额度按美元给: Free \$12, Pro \$18. 每种 runner 按自己的单价扣, Linux 2 核每分钟 \$0.006, 所以 \$12 正好是 2,000 分钟</Takeaway>

<AnalogyCard part="included compute usage" like="话费套餐里的通用余额" same="每月一份, 月初清零; 没绑卡就用完即停, 不会倒欠" diff="按 runner 单价扣: macOS 每分钟 $0.062, 是 Linux 2 核的 10 倍多; 每个 job 不满一分钟按一分钟算" />

改成美元后, 同样 \$12 在不同 runner 上差得很远

<DiagramSlot title="$12 在各种 runner 上能跑几分钟" caption="按 GitHub 计费页和 runner 价格页的单价 (2026-12-13 读) 用 $12 除, 向下取整. 私有仓库的 ubuntu-latest 是 Linux 2 核" >
  <BarCompare data={[{ runner: 'Linux 1 核 (slim)', min: 6000 }, { runner: 'Linux 2 核 arm64', min: 2400 }, { runner: 'Linux 2 核', min: 2000 }, { runner: 'Windows 2 核', min: 1200 }, { runner: 'macOS', min: 193 }]} x="runner" series={[{ key: 'min', label: '分钟' }]} horizontal legend={false} height={230} strong="Linux 2 核" valueLabel={(v) => v.toLocaleString('en-US')} />
</DiagramSlot>

设想一个测试卡死, job 跑满 6 小时才被 GitHub 杀掉. Linux 2 核是 360 × \$0.006 = \$2.16, 一个月额度的 18%; 换成 macOS 是 \$22.32, 一次就超过整月的 \$12

失败的 run 照样计费, 重跑另算. 10 分钟的 workflow 跑到第 5 分钟失败, 修好重跑, 一共记 15 分钟 ([GitHub Actions billing](https://docs.github.com/en/billing/concepts/product-billing/github-actions))

所以私有仓库先做这几件

- 每个 job 写 `timeout-minutes`; 只读的检查用 `ubuntu-slim`, 每分钟 \$0.002
- macOS 和 Windows 只在发版或夜里跑, 平时用 Linux
- 纯文档提交写 `[skip ci]`, 或者在提交末尾加 `skip-checks: true` ([Skipping workflow runs](https://docs.github.com/en/actions/how-tos/manage-workflow-runs/skip-workflow-runs))
- 打开 90% 和 100% 的用量邮件提醒

跳过也有坑: <Red>被跳过的 workflow, 检查会一直挂在 Pending</Red>

分支设了必需检查, 用 `paths` 过滤或 `[skip ci]` 跳过的 PR 就合不进去, 得再推一个不带跳过的提交

<Fold title="细节: 存储另算" meta="2 条">

- artifact 和 Packages 共用一份存储: Free 500 MB, Pro 1 GB; 缓存每个仓库另有 10 GB
- 存储按小时累计, 月中删掉 artifact 只停止以后的计费, 已经累计的照算

</Fold>

## 自建组织另开一本账, 只给组织名下的仓库用

<Takeaway>你建的免费组织是独立账户, 有自己的计划和每月 \$12, 和个人账户的 \$12 互不相干. 组织仓库里的 run 只扣组织的额度</Takeaway>

<AnalogyCard part="个人账户和组织" like="同一个人名下的两张储值卡" same="各有余额, 各自月初清零" diff="卡跟着仓库走: 仓库在谁名下刷谁的卡, 个人仓库刷不到组织卡上的余额" />

只记 "一个账户一本账", 容易以为建个组织就能给同一个仓库多一份额度. 想让某个私有项目用上组织的额度, 得把这个仓库本身转到组织名下 (这一条是从 "记仓库主人的账" 推出来的)

<CompareMatrix corner="每月" columns={['个人 Free', '个人 Pro', '组织 Free', '组织 Team']} highlightCol={2} rows={[{ label: '私有仓库额度', cells: ['$12, 约 2,000 分钟', '$18, 约 3,000 分钟', '$12, 约 2,000 分钟', '$18, 约 3,000 分钟'] }, { label: '公开仓库标准 runner', cells: [{ v: '免费', tone: 'good' }, { v: '免费', tone: 'good' }, { v: '免费', tone: 'good' }, { v: '免费', tone: 'good' }] }, { label: '同时跑的 job', cells: ['20, macOS 5', '40, macOS 5', '20, macOS 5', '60, macOS 5'] }, { label: 'artifact 与 Packages', cells: ['500 MB', '1 GB', '500 MB', '2 GB'] }, { label: '扣谁的额度', cells: ['个人账户', '个人账户', '这个组织', '这个组织'] }]} caption={<>出处: GitHub Actions billing 和 Actions limits 两页 (2026-12-13 读). limits 页的并发表只写 "Free", 组织 Free 按同一行填 <Unsure /></>} />

下一节把 Spark 的招数一条条搬过来看

## 和 Spark 的招数对照: 个人仓库先抄哪几招

Spark 的招数是为 ASF 的共用上限设计的, 搬到个人仓库要看仓库公开还是私有

<CompareMatrix corner="招数" columns={['Spark 省的是', '代价', '个人公开仓库', '个人私有仓库']} rows={[{ label: 'fork 里跑 PR', cells: ['上游的分钟和并发', '丢合并引用, 状态回填慢', '有外部贡献者才值得', '一般用不上'] }, { label: '合入后抽样', cells: ['合入后构建的次数', '跳过的改动晚两天才测', '提交密时可用', { v: '可用, 配夜间全量', tone: 'good' }] }, { label: '定时降频, 错开整点', cells: ['定时构建的分钟', '回归发现得晚', { v: '照抄', tone: 'good' }, { v: '照抄', tone: 'good' }] }, { label: '重测试只在 PR 或夜里', cells: ['每次构建的时长', '合入后才发现', { v: '照抄', tone: 'good' }, { v: '照抄, 尤其 macOS', tone: 'good' }] }, { label: '提交里写跳过', cells: ['整轮构建', '必需检查卡在 Pending', { v: '纯文档提交可用', tone: 'good' }, { v: '纯文档提交可用', tone: 'good' }] }, { label: 'AI 挑测试', cells: ['每次跑的测试量', 'AI 用量另计费, 可能漏测', { v: '不划算', tone: 'bad' }, { v: '不划算', tone: 'bad' }] }]} caption={<>Spark 一列来自上文引用的 PR 和 README; 个人仓库两列是我按 GitHub 计费规则推的, 没有逐项实测</>} />

## 放到我的项目里

<Apply tiers={['每次都跑', '去重, 取消旧的', '只跑改到的']} items={[{ path: 'HXLoLi/.github/workflows/agent-notes.yml', now: 'push 不限分支又监听 pull_request, PR 分支上同一提交跑两遍', next: 'push 只留 main, PR 分支交给 pull_request, 再加 concurrency 取消旧 run', from: 0, to: 1, label: 'Agent Notes Diff', target: 'push 只留 main' }]} />

## 什么时候不成立

<Boundary items={['Spark 的分钟数是维护者用公开 API 重建的某一周, 不含 fork 里的 CI; 抽样后的数字是等比估算, 不是实测', 'GitHub 的额度, 单价和并发上限会变; 本文按 2026-12-13 读到的文档写', '组织 Free 的并发按 limits 页 "Free" 一行推断; 并发是否按账户分开, 文档没写清', '按项目开组织是正常用法; 专门开空组织凑额度, 我没核对 GitHub 条款怎么看', '视频本身没有转写, 文中高天的观点只取自他在 #57461 的公开评论']} />

## 留着查

- ASF 的两份文档: [GitHub Actions Policy](https://infra.apache.org/github-actions-policy.html) 定上限, [GitHub Actions optimization](https://infra.apache.org/github-actions-optimization.html) 给做法
- Spark: [workflows README](https://github.com/apache/spark/blob/9cdb531421c5b6ce34f863d4445cf932cef7b1fa/.github/workflows/README.md), [#60045 抽样和用量统计](https://github.com/apache/spark/pull/60045), [#57461 AI 选测的讨论](https://github.com/apache/spark/pull/57461)
- GitHub: [计费](https://docs.github.com/en/billing/concepts/product-billing/github-actions), [上限](https://docs.github.com/en/actions/reference/limits), [2026-10-28 额度改成美元的公告](https://github.blog/changelog/2026-10-28-work-from-anywhere-with-a-new-connected-copilot-cloud-experience), [pull_request_target 默认封禁](https://github.blog/changelog/2026-11-02-pull_request_target-blocked-by-default-december-2)

<Recall items={[{ q: '朋友从自己的 fork 给我的公开仓库开 PR, 仓库里的测试用 pull_request 触发. 这次 run 花谁的额度?', a: <>我的. pull_request 事件只发到上游, run 在我的仓库里跑; 仓库公开时标准 runner 不扣钱, 只占我的并发位</> }, { q: 'Spark 给每个矩阵都写了 max-parallel: 20, 为什么还是违反 ASF 的 20 并发?', a: <>上限按 workflow 算, max-parallel 只管单个矩阵. 几个矩阵同时跑, 加起来就过了 20</> }, { q: 'master 上一个没被抽中的提交引入了 bug, 什么时候会被发现?', a: <>两条路先到先算: 之后某个被抽中的提交跑全量矩阵, 测的代码里已经含它; 或者轮到定时构建</> }, { q: '私有仓库只剩 $1, 跑一个 3 分 10 秒的 macOS job 够不够?', a: <>按 job 取整成 4 分钟, 4 × $0.062 = $0.248, 够; 同样的钱在 Linux 2 核上能跑 166 分钟</> }, { q: '我给博客的 CI 加了 paths 过滤, 只改 README 的 PR 合不进去了, 为什么?', a: <>被过滤掉的 workflow 不会跑, 它的检查一直是 Pending; 分支设了必需检查就会卡住. 推一个会触发它的提交, 或者把这项检查移出必需</> }, { q: '个人账户的 $12 用完了, 在自己的组织里新建一个空仓库, 原来那个私有仓库能接着跑吗?', a: <>不能. 原仓库的主人没变, 照样扣个人账户; 要把它本身转进组织, 之后的 run 才扣组织的额度 (推断)</> }]} />
