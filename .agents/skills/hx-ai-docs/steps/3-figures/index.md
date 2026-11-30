# 3 figures: 画结构图

只做一件事: 给提纲里标了配图的节配图. 产物是笔记同目录的 `fig-<名字>.svg`, 正文用 `<Figure src={require('./fig-x.svg').default} alt=... caption=... />` 引用. 这样 Figure 会把 SVG 内联渲染, 类名才生效. 写成图片路径字符串会走 `<img>`, 图会变成没样式的黑块

## 配什么

图是真结构: 节点和边对应真实的模块, 调用, 时序

- 谁和谁之间有数据流, 而且有一条路绕过了另一条: 结构图
- 两个参与方之间按时间来回: 泳道时序图
- 有阈值的时间或数量: 横向色带加刻度
- 一行代码里的位置关系: 逐字定位的代码行
- 不画图也说得清的, 用组件: 左右对照用 Compare, 三到五步的线性流程用 Flow, 一个起点按顺序试的几条路用 Fork. 都不合适就不配

## 怎么画

用 `scripts/svgfig.py`. 在 `ai-docs/.hx-staging/<主题>/figs.py` 里 import 它, 写坐标, 从仓库根运行, 直接存进笔记目录

```python
import sys

sys.path.insert(0, ".agents/skills/hx-ai-docs/scripts")
from svgfig import Fig

note = "ai-docs/<分类>/<笔记>"
f = Fig(520, 250, "谁在改文件, 谁在回答查询")
f.zone(6, 30, 150, 212)
f.text(14, 20, "谁在写文件", "h")
f.box(20, 188, 122, 36, "bash, sed", "pill pk", "pk")
f.box(220, 184, 140, 40, "磁盘上的文件")
f.line([(142, 206), (220, 206)], "pk")
f.line([(400, 30), (400, 240)], "sep", head=False)
f.save(f"{note}/fig-copy.svg")
```

类名的含义 (样式在 `src/components/KBNote/kb-note.css`)

- `box` 节点, `pill` 圆角胶囊, `ghost` 虚线框, `zone` 分组底色, `band` 色带
- `ln` 连线, `ah` 箭头 (line() 默认加, `head=False` 不加, `both=True` 两头都加), `nd` 节点组 (box() 自动加)
- `pk` 强调色, `gd` 次强调色, 可用在节点, 连线和文字上
- `dash` 虚线, 作为 line() 的 cls 传入. `sep` 泳道生命线, 写成 `line(pts, "sep", head=False)`, 生命线不带箭头
- 文字 `h` 小标题, `s` 小字, `b` 加粗

## 过关条件

- 提纲里标了配图的每个机制, 都有 `fig-*.svg` 或换成了 Compare / Flow / Fork, 并写进了 index.md
- 每个节点和每条边都对应来源里真实存在的东西
- 一张图只用一处强调色, 标的是这一节要说的那条路
- 手改过的 SVG 能被 `python3 -c "import xml.dom.minidom as m, sys; m.parse(sys.argv[1])" <文件>` 解析. svgfig 生成的不用查, 字是否出框留给第 4 步的截图
