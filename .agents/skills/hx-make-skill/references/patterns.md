# 编写模式 (patterns)

本文件的每个模式都标注了来源等级

- **[规范]** 公开标准强制, 违反会被拒
- **[官方]** 厂商文档明确建议
- **[共识]** 多个独立来源一致
- **[本仓约定]** 本仓自己定的写法

---

## 一. 模型触发的 description [官方]

本节只适用于**模型触发**的 skill. `name` 和 `description` 是模型**唯一**用来判断 "要不要加载这个 skill" 的输入, body 在触发之前完全不可见

### 构造公式

```
[做什么: 具体能力清单, 含关键名词] + [什么时候用: 触发场景 + 用户可能说的原话]
```

**好**

```yaml
description: Extracts text and tables from PDF files, fills PDF forms, and merges multiple PDFs. Use when working with PDF documents or when the user mentions PDFs, forms, or document extraction.
```

**坏**

```yaml
description: Helps with PDFs.
```

---

## 二. 自由度匹配 (degrees of freedom) [官方]

不同内容应该有不同的具体程度. 打个比方: **窄桥加悬崖需要护栏 (低自由度), 开阔原野允许多条路 (高自由度).**

| 自由度 | 形式 | 用在哪 |
|---|---|---|
| 高 | 纯文本指令 | 多种做法都行, 依赖上下文判断, 靠启发式 |
| 中 | 伪代码 / 带参数的脚本 | 有偏好做法, 允许一定变化, 配置影响行为 |
| 低 | 具体脚本, 极少参数 | 操作脆弱易错, 必须一致, 必须按固定顺序 |

**这条直接决定 "什么该放进 `scripts/`"**: 一个脆弱的多步流程应该写成低自由度的可执行脚本; 而 "多个方案怎么选" 应该留在 SKILL.md 里当高自由度指引

---

## 三. 三类 bundle 的边界 [官方]

| 目录 | 定义 | 何时建 | 是否进上下文 |
|---|---|---|---|
| `scripts/` | 可执行代码 | 同一段代码被反复重写, 或需要确定性可靠性 | 否 (可执行而不必读入) |
| `references/` | 供查阅的文档 | 模型工作时需要查 schema, API 文档, 政策 | 是 (按需) |
| `assets/` | 产出用资源 | 模板, 图标, 字体, boilerplate | 否 |

`references/` 与 `assets/` 的区别就是**是否进上下文**, 这是最容易混淆的一点

---

## 四. 怎么证明 skill 真的有用: forward-testing [官方]

**核心要求**: 让被测 agent **不知道**自己在被测, 把它当作一个接到任务的普通 agent

```
正确: Use $skill-x at /path/to/skill-x to solve problem y
错误: Review the skill at /path/to/skill-x; pretend a user asks you to...
```

**污染控制清单**

- 用 fresh threads 做独立验证
- 传**原始 artifact**, 不传自己的结论
- 不要给预期答案, 怀疑的 bug, 打算怎么修
- 每轮迭代后从源 artifact 重建上下文
- 清理上一轮留下的产物, 避免跨轮污染
- 只给最少的任务局部上下文

**判定规则**: 如果只有在被测 agent 看到泄漏的上下文时才能成功, 那么要么收紧 skill, 要么收紧测试设置, 不能相信这个结果

**为什么重要**: 它给出了 "skill 变好了" 的**可证伪判据**. 只靠 "分数涨了" 而不控制信息泄漏, 无法区分 "skill 有效" 和 "测试者已经知道答案"

---

## 五. 命名建议 [官方]

字段约束见 `references/spec-checklist.md` 第 2 节. 另外两条

- 优先用**动词开头**的短语描述动作
- 需要时用工具名做前缀提高可读性 (如 `gh-address-comments`)

---

## 六. 流程型 skill 的目录: 模板方法模式 [本仓约定]

流程型 skill 用**模板方法模式**组织, 不要把所有步骤平铺在 `references/` 里

```
steps/
├── 1-intake/
│   └── index.md          契约: 只做这一件事 / 产物 / 完成条件
├── 2-collect/
│   ├── index.md          契约
│   └── impl/             可插拔实现: 这一步的多种做法各一个文件
│       ├── article.md
│       └── video.md
└── ...
shared/                  跨步骤能力 (不属于任何单步的)
entries/                 独立入口 (不重叠于主流程的)
```

- `index.md` 是**契约**, 写清「这一步只做什么, 产物是什么, 完成条件是什么」
- `impl/` 是**实现**, 按场景/类型分文件. 加一种新做法 = 加一个文件, **契约不用改**
- SKILL.md 只列**步骤表** (谁 / 关心什么 / 契约在哪), 每行指向一个 `steps/<n>/index.md`, 不写具体做法
- `index.md` 每次走到这一步都读; 一步有多种做法时才建 `impl/`. SKILL.md 到 `index.md` 再到 `impl/` 这条两层链是允许的

这样扩展时改动面永远是「加一个文件」, 而不是「改索引 + 改正文 + 改引用」
