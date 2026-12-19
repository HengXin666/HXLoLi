# 视频和音频: 先转成 transcript 再读

来源是视频, 音频或字幕文件时, 先把它转成带时间戳的 transcript. 后面读机制, 找数字, 写 "怎么修" 的链接, 都以 transcript 为准

## 跑

从仓库根运行, 工作目录按主题分开

```bash
python3 .agents/skills/hx-ai-docs/scripts/transcribe/transcribe_cli.py '<url 或本地路径>' --work-dir /tmp/hx-transcribe-<主题>
```

- 顺序是: 用户给的字幕文件, 平台字幕 (yt-dlp), 最后才是本地 ASR (ffmpeg 转 16 kHz 单声道, FunASR paraformer-zh)
- 要走 ASR 时一开始就换成 `uv run --python 3.11 --with funasr --with modelscope --with torch --with torchaudio python <同一个脚本> ...`, 系统 Python 没有 FunASR. 首次会下载约 2.5 GB 模型到 `~/.cache/modelscope`
- 只要字幕时加 `--no-asr`, 平台字幕不可信时加 `--force-asr`
- B 站等站点要登录态时, 先问用户能不能用本机浏览器 cookies, 同意了再加 `--cookies-from-browser chromium` 或 `--cookies <文件>`. 不替用户登录
- 中文 ASR 不适合外语. 外语视频没有平台字幕时, 告诉用户这篇转不准, 不硬转

## 读

脚本打印 `TRANSCRIPT_PATH`, `PROVENANCE_PATH`, `METADATA_PATH`, `TRANSCRIPT_SOURCE`

- transcript 和 provenance 都要读. provenance 的 `transcript_source` 为空, 说明字幕和 ASR 都没成, 停下把 `errors` 告诉用户
- metadata (标题, 作者, 发布时间) 只用来写来源, 不当内容依据. 简介和评论也一样
- transcript 太长就按时间戳分块读, 每块 12k 到 20k 字, 先记每块的机制和时间点, 再合起来找核心模型
- 提纲里可以记时间点, 只给自己回查和抽帧用. 笔记里不写时间点: 正文, 图注和来源都不放几分几秒, 视频只在来源处写一次网址

## 截图

要用视频里的画面 (幻灯片, 代码, 架构图) 时, 先拿到视频文件. 转写脚本只下音频, 不留画面. 本地视频直接用原路径, 网址另下一份不超过 1080p 的纯画面 (要登录态时同上加 cookies 参数)

```bash
yt-dlp -f "bv*[height<=1080]/b[height<=1080]" -o "/tmp/hx-transcribe-<主题>/video.%(ext)s" "<url>"
ffmpeg -ss 00:03:12 -i /tmp/hx-transcribe-<主题>/video.* -frames:v 1 -q:v 2 /tmp/hx-transcribe-<主题>/shot-03-12.jpg
tesseract /tmp/hx-transcribe-<主题>/shot-03-12.jpg - -l chi_sim+eng --psm 6
```

抽帧和 OCR 结果都留在工作目录, 不放进笔记目录. 截图看不清就标 [不确定], 不按上下文猜图里写了什么

## 不编

- 时间点只用 transcript 里真有的戳
- ASR 会有错字. 专有名词, 人名, 数字对不上时标 [不确定], 不改成看似合理的写法
- transcript 为空或太短, 就停下说明原因, 不凭标题写
