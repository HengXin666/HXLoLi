# 3 figures: 配图

只做一件事: 给提纲里标了配图的地方配图. 每张图, 视频和 HTML 演示都要讲这一节的具体内容, 让人一眼有直观感受, 给人看技术和业务的重点, 不是公众号配图

## 删除测试 (每张图都过)

- 写得出 "看了这张图, 读者知道了 ___", 写不出就不放
- 把它删掉, 读者少知道什么? 什么都不少 (只是好看, 或者把旁边一句话画成了图), 就删
- 两张图回答同一个问题, 留一张. 只有两个数的对比写成一句话
- 不放头图, 氛围图, AI 生成的插画. 生成图只在承载参考信息时用 (例如照真实界面重画的示意, 每个元素对得上来源)
- 图题写成它回答的问题, caption 写口径和出处

## 配什么

| 要讲的 | 用什么 |
| --- | --- |
| 架构总览, 模块和数据流, 分层 | drawio SVG (首选) |
| 两三个参与方按时间来回 | drawio 泳道图; 要逐步看时用 `<Stepper>` + `<SeqDiagram>` |
| 一组可比的数, 实际值对目标 | `<BarCompare>`, `<Bullet>` (HX-UI 2 移植), 缩进放进 `<DiagramSlot>` 写图题, 不顶格 |
| 和别的方案或 App 比 | `<CompareMatrix>` 或 Markdown 表格, 行名可用 `<App>` 真图标 |
| 一行代码里的位置关系, 阈值色带 | `scripts/svgfig.py` 生成 `fig-*.svg` |
| 不画图也说得清的左右对照, 线性流程, 分叉 | KBNote 的 Compare / Flow / Fork |
| 动作和真实界面怎么动 (操作手感, 动画, 演讲里的现场演示) | `<Video bv="BV..." t="1:23">` 或 `yt="..."`, 只在看比读快时用 |
| 读者要自己拨参数才有感觉的关系 (阈值, 调度, 布局) | 同目录 `x.html` 加 `<HtmlDemo src="./x.html">` |

概念图只画真结构或真流程: 节点和边对应真实的模块, 调用, 时序. 优先 drawio SVG, 不手写内联 DOM 拼图

视频和 HTML 演示照样过删除测试, 多一问: 换成一张图加一句话, 读者少得到什么? 说不出就用图. 视频给 `t` 从讲到这件事的那一秒起播, caption 写为什么看比读好和出处; 演示的数据写进 html, 出处写在 caption

## drawio

画成笔记同目录的 `<名字>.drawio.svg` (导出时勾 "包含图表副本"), 单独一行引用: `![架构总览 ##w1100##](./overview.drawio.svg)`. 嵌法细节和暗色主题下的白底卡片见 `src/components/Explainer/CATALOG.md` 的 drawio 一节: 按白底配色, 不用接近白的浅色字

- 总览不超过 12 个节点左右, 390 宽的手机上不放大也认得出字; 放不下就拆成总览加分图, 细节进各节的图
- 每张 drawio 图在 `ai-docs/.hx-staging/<主题>/<图名>.sources.md` 留一张出处表: 一行一个节点或一条边, 写它对应的 `文件:行号` (固定提交) 或文档链接. 画完逐行对一遍, 对不上的边删掉. 这个目录不进 git

## svgfig

在 `ai-docs/.hx-staging/<主题>/figs.py` 里 import, 写坐标, 从仓库根运行, 直接存进笔记目录, 正文用 `<Figure src={require('./fig-x.svg').default} alt=... caption=... />` 引用 (写成图片路径字符串会走 `<img>`, 类名不生效)

```python
import sys

sys.path.insert(0, ".agents/skills/hx-ai-docs/scripts")
from svgfig import Fig

f = Fig(520, 250, "谁在改文件, 谁在回答查询")
f.box(20, 188, 122, 36, "bash, sed", "pill pk", "pk")
f.line([(142, 206), (220, 206)], "pk")
f.save("ai-docs/<分类>/<笔记>/fig-copy.svg")
```

类名 (样式在 `src/components/KBNote/kb-note.css`): `box` `pill` `ghost` `zone` `band` 节点和底色, `ln` `ah` 连线和箭头, `pk` `gd` 强调色, `dash` 虚线, `sep` 泳道生命线 (`head=False`), 文字 `h` `s` `b`

## 过关条件

- 每张图都写得出 "读者知道了 ___", 删除测试过了; 没有装饰图和插画
- 每个节点和每条边都对应来源里真实存在的东西, drawio 图的出处表逐行对过
- 总览在 390 宽下不放大能读; 视频和 HTML 演示各写得出 "看比读好在 ___"
- 一张图只用一处强调色, 标的是这一节要说的那条路
- drawio 图按白底配色; 手改过的 SVG 能被 `python3 -c "import xml.dom.minidom as m, sys; m.parse(sys.argv[1])" <文件>` 解析. 字是否出框留给第 4 步的截图
