# 第 2 步: 写提示词

只做一件事: 把第 1 步的清单变成一段英文提示词, 主角是看板娘, 她在亲手做这个项目做的事。

## 模板

```
Wide 2:1 banner illustration, polished anime key-visual style, dark navy background (#0d1117)
with soft <两到三种光色> glows. Subject in the RIGHT 60%; LEFT 40% calm dark empty space with
faint dot grid (reserved for text). The chibi brown-haired girl in a white lab coat from the
reference image <她的动作>, <道具 1>, <道具 2>, <道具 3>. <一句话氛围>.
Absolutely no text, no letters, no numbers, no logos, no watermark.
```

## 写法

- 她的动作就是项目的核心动词: 分拣信封 (邮箱聚合), 拿放大镜看 diff (代码审查), 按下审批按钮 (人工闸门推广规则)。
- 道具写到能画出来的程度: "glowing CPU/memory gauges" 而不是 "monitoring"。
- 屏幕和代码只画抽象色条, 写明 "no readable characters", 否则会出乱码字。
- 光色默认粉紫青; 项目有品牌色就换一种 (Cloudflare 橙, Go 绿)。

## 过关条件

- 模板里四个尖括号都填满, 且动作来自第 1 步清单的第一行。
- 结尾那句禁止文字原样保留。
- 和 `references/prompts.md` 里已有的提示词比, 主动作不重复。
