---
hxid: "hx-bc723a82"
title: "笔记本为什么涨价: 产品经理和经销商的两本账"
created_at: "2026-12-07"
model: "hark"
skill: ["hx-ai-docs"]
authors: "Heng_Xin"
tags: ["选购指标", "笔记本"]
mdx:
  format: mdx
---

# 笔记本为什么涨价: 产品经理和经销商的两本账

<Lead
why="5060 游戏本从 6000 涨到 1.2 万. 评论区说是厂商和经销商联手, 链条里的两个人讲的是另一回事" claim="零售价由稀缺往下传: 上游产能先卖给出价最高的 AI 买家, 下游每一环按货的流速定价, 缺货就涨, 淤货就降" use="买内存, 显卡, 手机这类共用瓶颈上游的东西时, 看流速和供货判断涨跌" />

来源是笔吧评测室 2026-12-06 发的采访视频 [笔记本电脑为何涨价? 我找了四位不同身份的人聊了聊](https://www.bilibili.com/video/BV1cgCMzDEoL/). 四位嘉宾里这篇只取两位: 某厂商的产品经理 ([01:08](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=68) 起) 和一位笔记本经销商 ([51:41](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3101) 起)

时间点按视频进度条写, 链接直接跳到那一秒. 原话是我从视频语音转写的, 听不清的人名和公司名不写或标 [不确定]

## 零售价由稀缺一路往下传, 每一环只看自己的货卖得多快

先把链条摆出来. 上游是台积电和内存厂这类产能, 中间是厂商, 再往下是经销商, 最后是消费者. 每一环能看见的东西都不一样, 定价的依据也不一样

<Flow caption="稀缺从上游传到零售价的路径" steps={[
{ name: "AI 公司出高价买走瓶颈产能", tone: "bad" }, { name: "厂商先承诺量, 交期到了才知道价", tone: "ok" }, { name: "经销商按库存撑几天调价", tone: "ok" }, { name: "有人下单, 这个价就站住了", tone: "good" }, ]} />

这条链上没有一环在做 "成本加利润". 上游按出价分产能, 厂商连成本都要等交期才知道, 经销商明说不看进价. 下面六节沿着这条链往下走, 后四节的主角是经销商

## 厂商下单时不知道成本, 不确定时先砍量

产品经理说内存的交期是 12 到 13 周 ([02:07](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=127)), 他只知道三个月后的成本, 第四个月就不知道了. 更难受的是行业变成了 "先谈量后谈价" ([02:28](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=148))

采购说要 1000G 内存, 订单下了, 单价不知道. 到交期上游报多少就是多少, 你可以不要, 他自己的评价是 "这不是耍流氓吗?" ([02:52](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=172))

<Flow caption="先谈量后谈价: 价格风险全落在下单的人身上" steps={[
{ name: "下单: 先承诺要 1000G 内存", tone: "ok" }, { name: "等 12 到 13 周交期", tone: "ok" }, { name: "交货时上游报价, 没得谈", tone: "bad" }, { name: "按这个成本上市, 卖不动就压货", tone: "bad" }, ]} />

朴素做法是照规划走. 2025 年底上市的产品, 2024 年底甚至 2025 年初就规划好了, 那时行业里没有成本疯涨的消息 ([03:28](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=208)). 按规划时的物料价定价, 产品照常上市

坏在成本是交期之后才揭晓的. 上市时价格已经高到卖不动, 而这个行业净利率是个位数, 卖 100 块挣 5 块 ([04:50](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=290)). 一台压住的机器从 100 打到 50 甩掉, 要之前卖 5 到 10 台才补得回来 ([05:04](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=304))

他们的做法是砍掉一部分产品, 干脆不上市 ([03:47](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=227)). 他认同一句行业里的话: 没有饿死的厂商, 只有撑死的 ([04:24](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=264)). 后面又说了一遍, 行业历史上死掉的厂商都是撑死的 ([05:10](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=310))

结果是 <Red>净利越薄, 压一台货要好几台的利润来填</Red>, 所以看不清成本时先砍量

通则: 一个环节能看清的成本只有一个交期那么长. 卖方市场里买方先承诺量, 价格风险就全在买方

## 瓶颈产能先卖给出价最高的买家, 低端货被挪到别的产线

经销商算过一笔账: 同样一张 5090, AI 公司愿意花 15 万买, 玩家愿意出 3 万, 这 3 万还是加过价的 ([58:22](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3502)). 所以 NV 现在给大陆供货的态度是 "你爱要不要" ([58:40](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3520))

他听到的满足率, 夸张的说法是 10% 到 20%, 小品牌是 0, DIY 几乎宣告结束. 大厂能给到 40% 到 50%, 这里也有水分, 因为大家知道只给四五成, 原来要 100 片就报 200 片 ([59:28](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3568))

同一时期, 3050 游戏本又出现了, 产品经理自己都说这是 "很恶心的配置" ([05:14](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=314)). 第一反应是厂商把仓库里的老芯片翻出来清库存

产品经理说这些 3050 全是新生产的, 行业按订单生产 ([05:23](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=323)). 台积电产能极其受限 ([05:37](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=337))

NV 把有限产能尽量分给利润率高, 营收多的芯片, 5050, 5060 这种毛利低的就降了优先级 ([06:26](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=386))

他凭记忆给了一组数: 2020 年 NV 全年营收不到 110 亿美元, 一大半来自游戏. 现在一个季度七八百亿, 七百多亿来自 AI, 游戏和车载芯片一起并进 others ([06:56](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=416)). 这组数是口述, 精度 [不确定]

修法藏在 3050 的产地里. 3050 是三星生产的, 不占台积电的产能 ([06:10](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=370)), 所以上游把它翻了回来. AMD 想趁机抢市场也抢不了, 经销商的解释是它的产能一样被挤占 ([71:46](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4306))

<Figure src={require('./fig-capacity.svg').default} alt="台积电产能优先给 AI 芯片, 游戏 GPU 降优先级; 三星产线生产 3050, 落到 4500 元游戏本" caption="出价低的需求在瓶颈上排不上队, 只能挪到不占瓶颈的产线" />

结果是 3050 游戏本日常卖 4500 左右 ([64:50](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3890)), 往上 5060 要 9000, 中间 6000 到 8000 没有游戏本 ([64:58](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3898))

经销商说 3050 的量比预期大 ([64:11](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3851)), 买的多是给孩子上大学, 上中专的家庭 ([64:24](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3864))

<Gold>低端货回来, 是需求被挪到了旁边的产线</Gold>, 不是技术倒退

通则: 共用一个瓶颈产能的商品, 价格由瓶颈上出价最高的用途决定. 出价低的用途只能找不占瓶颈的替代品

## 同样的涨价, 各家快慢不同, 差别在手里的低价料

内存涨价的比例对谁都一样, 可有的厂商新品涨了很多, 有的涨得少 ([17:38](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1058)). 评论区的猜测是厂商之间私下串通

朴素做法是买涨得少的那家, 觉得它良心. 或者等涨得多的那家回落

产品经理说不存在私下交流 ([17:58](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1078)). 差别来自去年没卖完的低价物料: A 手里有很多, 涨得慢. B 只有 10 片, 很快用完, 新成本一进来立刻就涨 ([18:14](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1094))

到年底大家的低价物料都耗完了, 原来卖得便宜的品牌也变得很贵 ([18:41](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1121)). 年初拉不齐的价格, 年底自己就拉齐了 ([18:54](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1134))

经销商那边是同一回事. 他说现在卖的所有价格都比现在的采购价低, 卖的是以前囤的货, 按老成本看还有利润 ([62:54](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3774)). 他比同行便宜也是因为这个 ([62:37](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3757))

所以看一个低价时, 先问这批货是哪个成本层进的. 涨价初期的低价是存量, 存量有多少, 低价就能撑多久

结果: <Gold>同一次涨价里的价差会收敛, 低价只活到存量耗完</Gold>

通则: 成本冲击下, 各家价格的差别主要来自库存的成本层 (先进先出), 和定价策略关系不大. 存量耗完, 差别就没了

## 经销商只看流速定价, 利润由最便宜的同行决定

主持人问他是不是趁乱收割. 他说他们看的是周转率 ([65:33](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3933)), 原话是 "我们卖货, 我们是不看成本的, 哪怕是别人送给我的" ([65:38](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3938))

他的算法: 控 30 天周转, 库里 2000 台, 一天就要卖 70 台. 低于 70 台就降价, 高于 70 台就涨价 ([66:03](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3963))

另一个输入是下个月的供货: 预期下个月这个型号还能给他 1000 台, 一天卖超过 30 台就涨 ([65:50](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3950))

朴素做法是进价加一个固定毛利. 消费者的直觉也差不多: 价格由成本决定, 成本没变就不该涨

成本加价在平台上活不下去. 拼多多, 抖音这类平台一个型号只露出一个坑位, 价最低的那家卖, 其他人就别卖了 ([66:28](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3988)). 只要有一个同行报得比他低, 他就卖不动 ([66:20](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3980))

所以利润不是他定的, 是友商定的 ([66:14](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3974)). 他管自己叫 "搬运工", 能做的只有控制流速 ([66:42](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4002))

<Figure src={require('./fig-flow-pricing.svg').default} alt="库存除以目标周转天数得到目标日销, 实际日销高于它就涨价, 低于就降价; 下月没货再涨" caption="进价不在这张图里. 平台只露最低价, 利润由报价最低的同行决定" />

今年 5060 就是这么涨上去的: 卖得太快, 一算库存撑不了 30 天就涨. 涨完还撑不了再涨, 再问下个月有没有货, 没有就接着涨 ([66:53](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4013))

在他眼里 "缺货和涨价是一个意思" ([60:27](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3627)). 平台上库存挂零, 等于价格涨到无穷大 ([58:09](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3489))

缺货还会换个样子涨. 他去联想提 5060, 厂商要他搭轻薄本, 提货价看着还是 1.2 万 ([60:02](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3602)). 卖的时候他要把轻薄本上亏的钱加进去, 卖到 1.3 万, 1.4 万 ([60:18](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3618))

反方向一样: 淤货一定降价, 和成本没关系 ([74:20](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4460)). "你不买我不买, 明天还能降两百" 真的有用, 难在做不到所有人都不买 ([67:38](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4058))

结果: <Red>零售价跟着库存天数走, 和进价无关</Red>. 想看价格往哪走, 看货卖得多快和下个月有没有货

通则: 多家卖同一个型号, 平台又只露一个最低价时, 定价看流速, 利润由最便宜的同行决定

## 预期要涨时不囤货就是死, 资金需求翻了四倍

品牌方会提前透露消息. 他点了联想, 惠普, 机械革命, 说他们正在下的生产计划成本都在涨 ([54:29](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3269)). 知道要涨的经销商只有一个动作: 囤货 ([54:42](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3282))

他的账: 原来 5000 台库存够周转, 现在要 1 万台 ([55:03](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3303)). 单台从 6000 涨到 1.1 万到 1.2 万 ([55:19](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3319)). 资金从 3000 万变成 1.2 亿 ([55:28](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3328)), 还要垫国补的钱 ([55:39](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3339))

他知道要涨的时间也最早. 他从改配看出来: 16G 升 32G 的加价从 200, 300 慢慢变成 500, 那是 2025 年四五月 ([51:54](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3114)). 产品经理说厂商供应链侧是 2025 年七八月 ([01:37](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=97))

朴素做法是往年那套: 看周转率, 库转看 35 天, 45 天 ([63:27](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3807)). 卖得快, 库存少, 就算健康

坏在同行手里有老成本的货. 三个月后你卖新进的货, 人家卖老成本的货, 你就被打死了. 他的原话是 "不囤货就是死" ([54:51](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3291))

今年 (2026) 看周转率的公司都没挣到钱, 货早甩掉了. 放半年, 5000 块的电脑变成 1 万 ([63:31](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3811)). 躺平的公司反而挣了钱 ([63:41](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3821))

修法是借钱囤货. 他举的例子: 正常 5000 万的资金, 借 1000 万能做 6000 万的生意. 现在要做 2.4 亿, 两个亿都得从外面借 ([56:05](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3365))

行业里做垫资, 融资的平台全部业绩大涨 ([55:48](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3348)), 银行和金融公司也一样, 只要做资金生意的都吃到了这波红利 ([56:26](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3386))

<Compare caption="同一个经销商, 往年和今年的两套做法" left={{
title: "往年: 看周转率", items: ["库转看 35 天, 45 天", "5000 台库存, 3000 万资金", "卖不动就割肉"], }} right={{title: "今年: 囤货", items: ["库存翻到 1 万台", "资金 1.2 亿, 大头靠借", "放半年 5000 块变 1 万, 没割肉"], }} />

结果是销量变少, 销售额还略有增长 ([62:17](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3737)). 他说 "今年不挣的更多, 我怎么对得起那么多借来的钱" ([62:33](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3753)). <Gold>涨价周期里库存是资产, 能借到钱的环节赚钱</Gold>

有一个细节值得记住: 他囤整机, 不赌内存. 采购问要不要囤内存, 他说 "我们不挣内存的钱, 我们是卖笔记本的", 内存涨他就加, 跌他就减 ([52:56](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3176))

通则: 预期价格单边上涨时, 周转率这个指标会反过来. 囤货的资金需求是库存倍数乘单价倍数, 增量靠借, 资金方先吃到红利

## 买卖双方站一边, 竞争在同类之间

评论区说涨价是经销商和厂商联手造成的 ([68:18](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4098)). 问他是不是和消费者站一边, 他说要分开讲: 消费者有 A, B 两个, 经销商也有 A, B 两个 ([68:30](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4110))

朴素做法是把账算在商家头上, 骂中间商, 等商家良心发现

假设有 100 个人愿意买, 他库存就 100 台, 其他消费者再喊也没用 ([68:47](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4127)). 成交的那个消费者和他是一边的, 两个人都觉得自己赚了 ([69:11](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4151))

他和友商永远是竞争, 消费者和消费者也是竞争 ([69:05](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4145)). 他判断需求只听一种声音: "我只看用钞票投票的那个声音, 我不看那个嘴巴的声音" ([60:45](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3645))

弹幕上喊贵的大多不买 ([61:10](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3670)). 挂在那儿有人下单, 货还缺, 他就继续跟厂家要货 ([60:45](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3645))

最大的那个消费者是 AI 公司. 他的说法是一头 "大象闯进来", 把打游戏的都挤开, 侵占的是产能 ([71:14](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4274) [71:30](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4290))

<Figure src={require('./fig-sides.svg').default} alt="买家 A, 买家 B 和 AI 公司抢同一批产能; 经销商 A 和 B 抢同一批买家; 一条成交线连着一个买家和一个卖家" caption="竖着看是竞争, 横着看是合作. 成交线两头的人是一边的" />

所以要把价格看成同类之间的竞价: 你在跟其他买家抢同一批货. 他的总结是消费者, 厂商, 经销商之间是合作, 厂商跟厂商, 经销商跟经销商, 消费者跟消费者才是竞争 ([72:04](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4324))

产品经理从厂商这头说了同样的事. 东西还会涨时, 货在谁手里谁都不着急卖, 就像房价还在涨时你不会着急今天卖房 ([19:42](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1182)). 主观上的联手他认为不存在 ([20:08](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1208))

能压价的只有两件事. 一是同类集体不买, 那样经销商也不进, 厂家也会跟 NV 说不要了 ([68:00](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4080)). 二是出现新的卖家, 比如其他厂家联合起来做轻薄本抢这块市场 ([73:33](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4413))

<Red>骂中间商压不下价, 定价的是最后下单的人</Red>

通则: 一个市场里, 价格由最后成交的那个买家决定. 你的对手是和你抢同一批货的同类, 交易对手和你在同一边

## 放到我的项目里

六条机制离开笔记本也成立. 下面是我会照着用的几处

- **买内存条, 显卡, 手机, NAS 硬盘**: 先看上游瓶颈产能被谁买走, 再看自己要的那档有没有被挪到替代产线. 被挪走的那档, 原产线不会很快回来
- **判断涨跌**: 看这个型号在平台上是不是长期挂零, 提货有没有搭售. 开始淤货的品类最先降, 经销商点名的是轻薄本 ([72:36](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4356))
- **抓早期信号**: 看加内存, 加硬盘的差价. 经销商从改配差价看出涨价, 比厂商供应链侧早三个月左右. 手机的大内存版本差价, 我推断能用同样的办法看
- **自己管库存或做小生意**: 净利薄又看不清成本时先砍量. 预期单边上涨时别拿周转率当指标, 也别卖掉自己不赚钱的那个零件去赌行情

<Apply tiers={["看成本新闻", "看流速和供货", "看改配差价"]} items={[
{ path: "HXLoLi/ai-docs/005-生活/001-购物/002-手机选购/001-手机选购指标", now: "按参数和首发价挑手机", next: "下单前看大内存版本的差价有没有在拉大, 拉大说明上游在涨", from: 0, to: 2, label: "手机选购", target: "看内存版本差价" }, { path: "HXLoLi/ai-docs/005-生活/001-购物/003-笔记本涨价的供应链视角", now: "看到涨价新闻就以为还会涨", next: "先看这个型号在平台上是不是挂零, 提货要不要搭售", from: 0, to: 1, label: "笔记本下单时机", target: "看挂零和搭售" }, ]} />

## 什么时候不成立

<Boundary items={[
"流速定价要求多家卖同一个型号, 平台只露最低价. 厂商强控价的品类 (官方统一价, 不许破价), 流速信号会被压住. 这条是我的推断, 视频没讲", "囤货只在单边上涨预期下成立. 预期一变, 囤货就要割肉. 太早认定涨到头也会亏: 经销商说某品牌囤的几万根内存翻倍就抛了, 挣了几百万, 之后内存还在涨 (52:23)", "借钱囤货要求涨幅大于资金成本. 涨价停住时, 1.2 亿的库存就成了负担", "买卖同一边只在供给受限时明显. 供给过剩时竞争压力转到卖家一侧, 经销商预测的轻薄本踩踏就是这种情况 (72:36)", "AI 需求降温, 瓶颈产能被让出来, 挤占就松了. 录制时 Intel, AMD, NV 的股票正在跌, 产品经理说没人说得清 (21:46). 他的判断是到 2028 年上半年不再涨, 但不会回到 2025 年的价 (21:23)", "视频里的数字都是两位嘉宾的口述, 没有公开数据可核对. 5000 台库存, 1.2 亿资金是这一家经销商的量级, 不代表全行业", ]} />

## 留着查

- 视频时间轴: 产品经理 [01:08](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=68) 到 25:29, 经销商 [51:41](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=3101) 到 75:00. 另外两位嘉宾这篇没写
- 产品经理讲了没展开的三点. 营销费用按营收乘比例给, 不看销量 ([20:42](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1242)). 成本向企业转移企业接受, 向消费者转移消费者不接受, 所以他觉得 AIPC 的说法有问题 ([13:49](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=829)). "是刚需多贵都买, 不是刚需多便宜都不买", 但刚需本身很模糊 ([23:00](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=1380))
- 经销商的预测: 游戏本接下来一年不降, 轻薄本会踩踏 ([72:36](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4356)). 品牌都转做轻薄本求活, 某品牌 [不确定] 准备从 10 万台做到 20 万台, 七彩虹也在做, DIY 厂家在裁员 ([72:47](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4367)). 上十万台的轻薄本库存已经扛不住 ([74:37](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4477))
- 搭来的轻薄本他愿意亏着卖: 一台游戏本赚 2000, 搭来的轻薄本一台贴 200 再亏 200 也划算 ([74:11](https://www.bilibili.com/video/BV1cgCMzDEoL/?t=4451)). 搭售比例 ASR 听不清, [不确定]
