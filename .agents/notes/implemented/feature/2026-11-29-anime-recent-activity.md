# Agent Note: 「最近在看」按进度活动时间选取, 覆盖在看 / 看完 / 搁置

Status: implemented

Decision-ID: anime-recent-activity

## Code

- `src/utils/anime/recent.ts`
- `src/components/home/HomeAnime.tsx`

## Problem

首页「在追的番」只取 watch_status 为在看的番, 按 last_update 排. 两个问题: 只标了在看但很久没看的番一直占着位置; 刚看完的老番 (状态是看过) 永远进不来, 而这恰恰是"最近在看"的一部分. 同时 last_update 被 2026-11-06 的标注同步冲成同一晚, 排序本身也不可信, GitHub 主页卡片因此退回按放送日期排, 两边口径不一致.

## Decision

- 数据侧: HXLoLi-ANiMe 用 git 快照把 last_update 修回进度变化时间 (anime-last-update-repair), 爬虫只在状态或已看集数变化时推进它.
- 选取: `pickRecent` 取在看 / 看过 / 搁置, 按 last_update 倒序前 6. 想看没有进度, 抛弃不展示. 不按状态分组, 很久没动的在看自然沉下去.
- 展示: 封面左上角阶段角标 (在看主色呼吸点 / 看完绿 / 搁置灰), 底部进度条 (看完记满), 元信息 "已看 / 总话 · 几天前"; 在看且已放送集数多于已看时多一行 "更新到第 N 话".
- 区块标题改为「最近在看」. GitHub 主页卡片 (HengXin666/py/anime_card.py) 用同一套规则.

## Alternatives considered

- 什么都不做, 只修 last_update: 最强理由是改动最小. 否决: 修好排序后仍然只看在看, 看完的老番还是进不来.
- 复用番剧库的"最近更新"排序 (filters.ts) 直接取前 6: 最强理由是已有逻辑. 否决: 它包含想看和抛弃, 首页不该展示; 也没有阶段和落后集数.
- 在看优先, 其余补位: 最强理由是突出正在追的. 否决: 标了在看但几个月没动的番又会排到刚看完的番前面, 正是要解决的问题.

## Consequences

- 首页与 GitHub 主页卡片口径一致, 都由 last_update 驱动; 改标签 / 评分不会打乱顺序.
- 在看的番需要 episodes 的 air_date 才能算出落后集数, lite 索引 (ANiMeIndex.json) 已保留该字段.
