/**
 * 首页"仓库依赖图"的唯一数据源.
 *
 * 加仓库: 往 projects 追加一条. image 可省略, 详情卡就不显示图.
 * 加连线: 只写能在对方仓库里指到文件的关系, evidence 写文件路径和那一行的要点.
 *   找不到文件、只靠 README 或用途推出来的关系, 把 inferred 设为 true, 图上画成浅色细虚线.
 * 边的方向: from 是使用方, to 是被用到的仓库 (提供方). 关系图把提供方排在左边, 箭头指向提供方.
 *
 * 统计范围: HengXin666 名下、ECOSYSTEM_SINCE 之后仍有推送的非 fork 公开仓库.
 * 私有仓库 (例如 HXLoLis 的私有子模块) 不出现在这份数据里. 名下的 fork 全部来自别人的仓库, 所以目前没有 fork 边;
 * 唯一的 fork 类边是推断.
 * 连线在 2026-11-29 逐个对过 .gitmodules、package.json、pyproject.toml、go.mod、CMake 与 .github/workflows.
 */

export const ECOSYSTEM_SINCE = "2024-10-31";

export type EdgeKind = "depends" | "submodule" | "workflow" | "data" | "fork";

export type EcosystemProject = {
    id: string;
    name: string;
    summary: string;
    stack: string[];
    repo: string;
    demo?: string;
    docs?: string;
    /** 站点根相对路径, 带前导斜杠. 没有图就不写. */
    image?: string;
    pushedAt: string;
};

export type EcosystemEdge = {
    from: string;
    to: string;
    kind: EdgeKind;
    /** 没有文件级证据, 只是推断. */
    inferred?: boolean;
    /** 证据所在的文件路径 (在 from 仓库里) 和要点. */
    evidence: string;
};

/** 图例顺序即此顺序. */
export const edgeKinds: Record<EdgeKind, { label: string; hint: string }> = {
    depends: { label: "依赖", hint: "package.json / pyproject.toml / go.mod / CMake 里写明的库依赖" },
    submodule: { label: "子模块", hint: ".gitmodules 里的 git submodule" },
    workflow: { label: "工作流", hint: "GitHub Actions 里 uses 或检出、安装对方仓库" },
    data: { label: "数据", hint: "运行时经 CDN / API / 检出读取对方仓库的数据或页面" },
    fork: { label: "派生", hint: "从对方仓库长出来; 目前只有推断" },
};

const gh = (name: string) => `https://github.com/HengXin666/${name}`;

export const projects: EcosystemProject[] = [
    {
        id: "c-to-cpp",
        name: "C-To-Cpp",
        summary: "从 C 转到 C++ 的代码笔记, 覆盖面向对象、STL 和 C++11 到 C++20 的常见特性.",
        stack: ["C++"],
        repo: gh("C-To-Cpp"),
        image: "/img/ecosystem/cover-c-to-cpp.svg",
        pushedAt: "2024-11-13",
    },
    {
        id: "cppreference-zh-cn",
        name: "cppreference-zh-cn",
        summary: "cppreference 中文镜像, 个人查阅用, 部署在 GitHub Pages.",
        stack: ["Docs"],
        repo: gh("cppreference-zh-cn"),
        demo: "https://hengxin666.github.io/cppreference-zh-cn/",
        image: "/img/ecosystem/cover-cppreference-zh-cn.webp",
        pushedAt: "2026-11-23",
    },
    {
        id: "hxtest",
        name: "HXTest",
        summary: "现代 C++ 的实验仓库. 反射、协程、io_uring / IOCP、线程池都先在这里试, README 把修过的实现指到 HXLibs.",
        stack: ["C++20", "CMake"],
        repo: gh("HXTest"),
        image: "/img/project/hxtest.png",
        pushedAt: "2026-05-04",
    },
    {
        id: "cpp-cmake-template",
        name: "Cpp-CMake-Template",
        summary: "跨平台的现代 C++ CMake 模板, 自带 ctest 和 GitHub 测试工作流.",
        stack: ["C++", "CMake"],
        repo: gh("Cpp-CMake-Template"),
        image: "/img/ecosystem/cmake-template.webp",
        pushedAt: "2025-07-30",
    },
    {
        id: "hxlolihub",
        name: "HXLoLiHub",
        summary: "Docusaurus 主题魔改. 组合代码块、网页里改 draw.io、内嵌编辑器、giscus 评论都先长在这里.",
        stack: ["TypeScript", "React", "Docusaurus"],
        repo: gh("HXLoLiHub"),
        demo: "https://hengxin666.github.io/HXLoLiHub/",
        image: "/img/ecosystem/hxlolihub.webp",
        pushedAt: "2025-05-03",
    },
    {
        id: "vscode-claude-auto",
        name: "vscode-claude-auto",
        summary: "一行命令, 让 VS Code 终端直接进入 Claude 的免确认模式. 后来的统一启动器是 HX-AI-Cli.",
        stack: ["VS Code"],
        repo: gh("vscode-claude-auto"),
        image: "/img/ecosystem/cover-vscode-claude-auto.svg",
        pushedAt: "2026-05-07",
    },
    {
        id: "claude-egress-template",
        name: "claude-egress-template",
        summary: "Claude 出口代理的配置模板.",
        stack: ["Python"],
        repo: gh("claude-egress-template"),
        image: "/img/ecosystem/cover-claude-egress-template.svg",
        pushedAt: "2026-10-11",
    },
    {
        id: "dsh-quality-inspection",
        name: "dsh-quality-inspection",
        summary: "从 DeepSeek Harness 抽出来的项目体检技能: 查文档和上下文是否过期, 再建议门禁.",
        stack: ["JavaScript"],
        repo: gh("dsh-quality-inspection"),
        image: "/img/ecosystem/cover-dsh-quality-inspection.svg",
        pushedAt: "2026-08-15",
    },
    {
        id: "hx-ass-skill",
        name: "HX-Ass-Skill",
        summary: "把带中文和振假名的 K 轴歌词做成番剧风 ASS 卡拉 OK 特效, 输出后可在 Aegisub 里套模板.",
        stack: ["Python", "ASS"],
        repo: gh("HX-Ass-Skill"),
        image: "/img/ecosystem/cover-hx-ass-skill.svg",
        pushedAt: "2026-03-18",
    },
    {
        id: "anime-rename",
        name: "ANiMeRenameTools",
        summary: "把番剧文件名整理成 Jellyfin 能刮削的样子.",
        stack: ["Python"],
        repo: gh("ANiMeRenameTools"),
        image: "/img/ecosystem/cover-anime-rename.svg",
        pushedAt: "2025-03-08",
    },
    {
        id: "vscode-string-replacer",
        name: "vscode-string-replacer",
        summary: "可配置的一键替换. 默认把笔记里的一部分中文标点换成英文标点.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("vscode-string-replacer"),
        image: "/img/project/vscode-string-replacer.png",
        pushedAt: "2026-07-18",
    },
    {
        id: "vscode-window-switch",
        name: "vscode-window-switch",
        summary: "Window Deck: 在多个 VS Code 窗口之间切换.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("vscode-window-switch"),
        image: "/img/ecosystem/cover-vscode-window-switch.svg",
        pushedAt: "2026-07-29",
    },
    {
        id: "vscode-agent-view",
        name: "vscode-agent-view",
        summary: "VS Code 里查看 Agent 会话的扩展.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("vscode-agent-view"),
        image: "/img/ecosystem/cover-vscode-agent-view.svg",
        pushedAt: "2026-07-26",
    },
    {
        id: "open-new-window",
        name: "open-new-window",
        summary: "右键文件, 用它所在目录作为工作区, 在新的 VS Code 窗口打开.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("open-new-window"),
        image: "/img/ecosystem/cover-open-new-window.svg",
        pushedAt: "2026-07-18",
    },
    {
        id: "vscode-sync-tool",
        name: "vscode-sync-tool",
        summary: "备份和恢复 VS Code 的配置与插件.",
        stack: ["Python"],
        repo: gh("vscode-sync-tool"),
        image: "/img/ecosystem/cover-vscode-sync-tool.svg",
        pushedAt: "2026-01-24",
    },
    {
        id: "hx-arch-linux-install",
        name: "HX-Arch-Linux-Install",
        summary: "个人常用软件的 Arch Linux 安装脚本, 作者标明未经严格测试.",
        stack: ["Shell"],
        repo: gh("HX-Arch-Linux-Install"),
        image: "/img/ecosystem/cover-hx-arch-linux-install.svg",
        pushedAt: "2026-01-31",
    },
    {
        id: "android-permission-lab",
        name: "android-permission-lab",
        summary: "Kotlin 原生的权限申请模板, 按功能分页演示真实申请和国产系统上的测试入口.",
        stack: ["Kotlin", "Android"],
        repo: gh("android-permission-lab-by-gpt"),
        image: "/img/ecosystem/cover-android-permission-lab.svg",
        pushedAt: "2026-06-17",
    },
    {
        id: "nvidia-register",
        name: "nvidia-register",
        summary: "NVIDIA BUILD 的注册脚本, 带识图过验证和 API key 创建.",
        stack: ["Python"],
        repo: gh("nvidia-register"),
        image: "/img/ecosystem/cover-nvidia-register.webp",
        pushedAt: "2026-08-04",
    },
    {
        id: "streak-stats",
        name: "github-readme-streak-stats",
        summary: "GitHub streak 统计页的自有部署.",
        stack: ["PHP"],
        repo: gh("github-readme-streak-stats"),
        demo: "https://github-readme-streak-stats-two-coral-24.vercel.app",
        image: "/img/ecosystem/cover-streak-stats.svg",
        pushedAt: "2026-11-26",
    },
    {
        id: "hxlibs",
        name: "HXLibs",
        summary: "现代 C++20 协程网络库. Linux 走 io_uring, Windows 走 IOCP, 同时带 HTTP、WebSocket、JSON 和无宏反射.",
        stack: ["C++20", "io_uring", "IOCP", "CMake"],
        repo: gh("HXLibs"),
        docs: "https://hengxin666.github.io/HXLoLi/docs/开源项目/HXLibs/简介",
        image: "/img/project/hxlibs.png",
        pushedAt: "2026-07-30",
    },
    {
        id: "hxcin",
        name: "HXCin",
        summary: "Java 里的 _getch(): 非阻塞、不回显的按键读取, 基于 Swing, 不侵入调用方.",
        stack: ["Java", "Swing"],
        repo: gh("HXCin"),
        image: "/img/ecosystem/cover-hxcin.svg",
        pushedAt: "2025-04-13",
    },
    {
        id: "hx-cdn-forge",
        name: "HX-CDN-Forge",
        summary: "GitHub 文件的 CDN 选择器. 博客加载变慢之后抽出来的轮子: 测速选节点, 大文件分块并行.",
        stack: ["TypeScript", "React"],
        repo: gh("HX-CDN-Forge"),
        image: "/img/ecosystem/cover-hx-cdn-forge.svg",
        pushedAt: "2026-04-04",
    },
    {
        id: "hx-datalock",
        name: "HX-DataLock",
        summary: "写后不可读的加密 SDK. 公共存储里只放密文, 持有主密码的人在本地解开.",
        stack: ["Python", "TypeScript"],
        repo: gh("HX-DataLock"),
        image: "/img/ecosystem/datalock.webp",
        pushedAt: "2026-10-31",
    },
    {
        id: "hx-git-db",
        name: "HX-Git-DB",
        summary: "把 Git 仓库当成小文件数据库. 零依赖, 给 GitHub Actions 做持久化, 私有仓库就能当存储.",
        stack: ["Python", "Git"],
        repo: gh("HX-Git-DB"),
        image: "/img/ecosystem/cover-hx-git-db.svg",
        pushedAt: "2026-04-19",
    },
    {
        id: "hx-ui",
        name: "HX-UI",
        summary: "React 组件库, 设计语言叫 open-vetta. 文档站可交互, 组件和图表给审查台和控制台共用.",
        stack: ["TypeScript", "React"],
        repo: gh("HX-UI"),
        demo: "https://hengxin666.github.io/HX-UI/",
        image: "/img/ecosystem/cover-hx-ui.webp",
        pushedAt: "2026-11-29",
    },
    {
        id: "hx-memory",
        name: "HX-Memory",
        summary: "可插拔的 Agent 记忆层. 把一个仓库里确认过的教训推广成其他项目的规则, 推广前要人点确认.",
        stack: ["TypeScript"],
        repo: gh("HX-Memory"),
        image: "/img/ecosystem/cover-hx-memory.webp",
        pushedAt: "2026-11-25",
    },
    {
        id: "vscode-updater",
        name: "vscode-extension-github-updater",
        summary: "给 VS Code 扩展用的 GitHub Release 更新器, 负责拉 VSIX 并协调全部窗口重载.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("vscode-extension-github-updater"),
        image: "/img/ecosystem/cover-vscode-extension-github-updater.svg",
        pushedAt: "2026-07-18",
    },
    {
        id: "hxloli-music",
        name: "HXLoLi-Music",
        summary: "博客的音乐和字幕仓库. 主站通过 jsDelivr 拉取播放列表、音频和 ASS.",
        stack: ["Python", "JSON"],
        repo: gh("HXLoLi-Music"),
        image: "/img/ecosystem/cover-hxloli-music.svg",
        pushedAt: "2026-11-28",
    },
    {
        id: "hxloli-anime",
        name: "HXLoLi-ANiMe",
        summary: "博客的番剧数据仓库. 主站用 HX-CDN-Forge 的 tag 方式经 CDN 加载.",
        stack: ["Python", "JSON"],
        repo: gh("HXLoLi-ANiMe"),
        image: "/img/ecosystem/cover-hxloli-anime.svg",
        pushedAt: "2026-11-28",
    },
    {
        id: "hx-cf-loli-img",
        name: "HX-CF-LoLi-Img",
        summary: "二次元随机图片 API. Cloudflare R2 存图, Workers 出接口, 附带 Python SDK.",
        stack: ["JavaScript", "Cloudflare"],
        repo: gh("HX-CF-LoLi-Img"),
        demo: "https://img.woa.qzz.io/",
        image: "/img/ecosystem/cover-hx-cf-loli-img.svg",
        pushedAt: "2026-05-05",
    },
    {
        id: "hx-workflows",
        name: "HX-Workflows",
        summary: "自用工作流总线. 其中 bilibili-api 负责 B 站 token 和接口, 依赖 HX-Git-DB 存状态.",
        stack: ["Python", "GitHub Actions"],
        repo: gh("HX-Workflows"),
        image: "/img/ecosystem/cover-hx-workflows.webp",
        pushedAt: "2026-11-28",
    },
    {
        id: "hx-houtiku",
        name: "HX-HouTiKu",
        summary: "自建的端到端加密推送. HX-Recall 觉得邮件难用之后, 推送改走这里.",
        stack: ["TypeScript", "Cloudflare"],
        repo: gh("HX-HouTiKu"),
        demo: "https://houtiku.woa.qzz.io/",
        image: "/img/ecosystem/houtiku.webp",
        pushedAt: "2026-04-26",
    },
    {
        id: "hx-email",
        name: "HX-Email",
        summary: "邮箱聚合: 微软、谷歌和 IMAP, 可收发, 也能接 Cloudflare 临时邮箱, Docker 部署.",
        stack: ["Python", "TypeScript", "Docker"],
        repo: gh("HX-Email"),
        image: "/img/ecosystem/hx-email.webp",
        pushedAt: "2026-11-25",
    },
    {
        id: "hx-ai-review",
        name: "HX-AI-Review",
        summary: "部署在 Cloudflare 上的代码与上下文审查. 可复用工作流 review.yml, 管理端使用 HX-UI.",
        stack: ["TypeScript", "Cloudflare"],
        repo: gh("HX-AI-Review"),
        image: "/img/ecosystem/ai-review.webp",
        pushedAt: "2026-11-25",
    },
    {
        id: "hx-pxy",
        name: "hx-pxy",
        summary: "Linux 上的多节点代理控制面: 订阅、去重、质量检测、分组和多端口出口.",
        stack: ["Go", "React"],
        repo: gh("hx-pxy"),
        image: "/img/ecosystem/hx-pxy.webp",
        pushedAt: "2026-11-18",
    },
    {
        id: "hx-music",
        name: "HX-Music",
        summary: "Qt6 / QML 音乐播放器, 面向 KDE Wayland. ASS 悬浮歌词, 并能爬取、生成日语注音. HXLibs 以子模块链进来.",
        stack: ["C++20", "Qt6", "QML", "Python"],
        repo: gh("HX-Music"),
        image: "/img/ecosystem/hx-music.webp",
        pushedAt: "2025-10-02",
    },
    {
        id: "hx-pdf-app",
        name: "HX-PDF-App",
        summary: "Windows 上的 Qt + MuPDF 客户端, Linux 上的 C++ 后端. 后端目录里嵌了一份 HXLibs, 不是子模块.",
        stack: ["C++", "Qt", "MuPDF", "CMake"],
        repo: gh("HX-PDF-App"),
        image: "/img/ecosystem/cover-hx-pdf-app.svg",
        pushedAt: "2025-05-26",
    },
    {
        id: "hx-linux-monitor",
        name: "HX-LinuxMonitor",
        summary: "Linux 内核模块演示: 文件监控和网络请求监控, 配一个 Qt 界面.",
        stack: ["C", "Qt"],
        repo: gh("HX-LinuxMonitor"),
        image: "/img/ecosystem/cover-hx-linux-monitor.svg",
        pushedAt: "2025-06-28",
    },
    {
        id: "hxloli",
        name: "HXLoLi",
        summary: "这份博客本身. 主题从 HXLoLiHub 长出来, 笔记、番剧和带 ASS 歌词的播放器都在这里.",
        stack: ["TypeScript", "React", "Docusaurus"],
        repo: gh("HXLoLi"),
        demo: "https://hengxin666.github.io/HXLoLi/",
        image: "/img/project/hxloli.png",
        pushedAt: "2026-11-28",
    },
    {
        id: "hxloli-nagame",
        name: "HXLoLi-NaGaMe",
        summary: "博客的浏览器插件, 用来解开站内受保护页面. 支持 Chrome 和 Firefox.",
        stack: ["JavaScript"],
        repo: gh("HXLoLi-NaGaMe"),
        image: "/img/ecosystem/nagame.webp",
        pushedAt: "2026-10-25",
    },
    {
        id: "hx-recall",
        name: "HX-Recall",
        summary: "B 站收藏夹清灰: 定时挑出收藏, 推送给你. 状态放进 HX-Git-DB, 推送走 HX-HouTiKu.",
        stack: ["Python", "GitHub Actions"],
        repo: gh("HX-Recall"),
        image: "/img/ecosystem/cover-hx-recall.webp",
        pushedAt: "2026-05-09",
    },
    {
        id: "hx-video-summary",
        name: "HX-Video-Summary",
        summary: "视频转写和总结. FunASR 做中文识别, 再生成 PPT. 工作流从 HX-Git-DB 取 B 站 token, 并检出 HX-Workflows.",
        stack: ["Python", "FunASR"],
        repo: gh("HX-Video-Summary"),
        demo: "https://HengXin666.github.io/HX-Video-Summary/",
        image: "/img/ecosystem/cover-hx-video-summary.svg",
        pushedAt: "2026-05-29",
    },
    {
        id: "hx-bcp",
        name: "HX-BCP",
        summary: "指纹浏览器、省流缓存代理和出口代理合成的调试链路. 控制台用 HX-UI, 审查走 HX-AI-Review 的工作流.",
        stack: ["Python", "TypeScript", "React"],
        repo: gh("HX-BCP"),
        image: "/img/ecosystem/cover-hx-bcp.webp",
        pushedAt: "2026-11-23",
    },
    {
        id: "hx-ai-cli",
        name: "HX-AI-Cli",
        summary: "交互式启动器, 统一拉起 Codex、Claude、Gemini 等 CLI, 并能写进 VS Code 终端配置. 由 vscode-claude-auto 那类一次性脚本演化而来.",
        stack: ["Python"],
        repo: gh("HX-AI-Cli"),
        image: "/img/ecosystem/cover-hx-ai-cli.svg",
        pushedAt: "2026-06-13",
    },
    {
        id: "hx-novel-sync",
        name: "HX-NovelSync",
        summary: "按番茄小说接口定时抓更新, 打成 Release. 听书链路的第一站.",
        stack: ["Python", "GitHub Actions"],
        repo: gh("HX-NovelSync"),
        image: "/img/ecosystem/cover-hx-novel-sync.svg",
        pushedAt: "2026-04-11",
    },
    {
        id: "hx-saybook",
        name: "HX-SayBook",
        summary: "多角色、多情绪的小说配音. LLM 拆台词, TTS 合成, 导出 MP3 和字幕.",
        stack: ["Python", "React", "FastAPI"],
        repo: gh("HX-SayBook"),
        image: "/img/ecosystem/cover-hx-saybook.svg",
        pushedAt: "2026-02-23",
    },
    {
        id: "hx-nekomimi",
        name: "HX-NekoMimi",
        summary: "Android 本地听书. 支持常见音频和 SRT / ASS 字幕, 记住播放进度.",
        stack: ["Kotlin", "Android"],
        repo: gh("HX-NekoMimi"),
        image: "/img/ecosystem/cover-hx-nekomimi.svg",
        pushedAt: "2026-03-08",
    },
    {
        id: "hx-resume",
        name: "HX-Resume",
        summary: "简历编辑和版本管理. 可导出 HTML、PDF、Markdown 和高清 PNG, 数据可同步到私有仓库.",
        stack: ["TypeScript"],
        repo: gh("HX-Resume"),
        demo: "https://hengxin666.github.io/HX-Resume/",
        image: "/img/ecosystem/hx-resume.webp",
        pushedAt: "2026-07-27",
    },
    {
        id: "lolioa",
        name: "LoLiOA",
        summary: "给二次元团队用的 OA 门户, 静态站, 可放到 GitHub Pages 或 Cloudflare Workers.",
        stack: ["TypeScript", "React"],
        repo: gh("LoLiOA"),
        image: "/img/ecosystem/lolioa.svg",
        pushedAt: "2026-07-26",
    },
    {
        id: "hx-anime",
        name: "HX-ANiMe",
        summary: "可私有部署的力导向图. 保存 n 对 n 的关系, 并在设备之间同步. Spring Boot、Vue 和 Python 爬虫.",
        stack: ["Java", "Vue", "Python"],
        repo: gh("HX-ANiMe"),
        image: "/img/ecosystem/hx-anime-live.webp",
        pushedAt: "2024-12-23",
    },
    {
        id: "bilibili-danmaku",
        name: "BiLiBiLi_DanMu_Crawling",
        summary: "B 站历史弹幕爬取, 含高级弹幕和代码弹幕. 尽量用更少的请求拿全弹幕, 可 Docker 部署.",
        stack: ["Python", "TypeScript", "React"],
        repo: gh("BiLiBiLi_DanMu_Crawling"),
        demo: "https://hengxin666.github.io/BiLiBiLi_DanMu_Crawling/",
        image: "/img/ecosystem/danmaku-live.webp",
        pushedAt: "2026-11-28",
    },
    {
        id: "hx-anime-kao",
        name: "HX-ANiMe-KaO",
        summary: "基于 ResNet18 的二次元表情识别, 带训练脚本和 WebUI. 人工智能课的期末项目.",
        stack: ["Python"],
        repo: gh("HX-ANiMe-KaO"),
        image: "/img/ecosystem/kao.webp",
        pushedAt: "2025-06-13",
    },
    {
        id: "hx-kado",
        name: "HX-KaDo",
        summary: "用静态 SVG 生成 README 卡片. 构建期产出文件, 线上只提供静态资源.",
        stack: ["TypeScript", "Vite"],
        repo: gh("HX-KaDo"),
        image: "/img/ecosystem/cover-hx-kado.svg",
        pushedAt: "2026-07-05",
    },
    {
        id: "hx-mimimi",
        name: "HX-MiMiMi",
        summary: "粉色主题的 Android 闹钟和日历, 支持工作日重复、倒数日和防赖床.",
        stack: ["Kotlin", "Android"],
        repo: gh("HX-MiMiMi"),
        image: "/img/ecosystem/cover-hx-mimimi.svg",
        pushedAt: "2026-06-13",
    },
    {
        id: "hx-aikanarazu",
        name: "HX-AiKaNaRaZu",
        summary: "一键装进仓库的 AI Coding 技能包. 调度器先看仓库, 再调用其余技能.",
        stack: ["Shell"],
        repo: gh("HX-AiKaNaRaZu"),
        image: "/img/ecosystem/cover-hx-aikanarazu.svg",
        pushedAt: "2026-07-18",
    },
    {
        id: "freebuff-proxy",
        name: "freebuff-proxy",
        summary: "freebuff 的反代, Docker 部署, 多账号, 超时会自己中断会话.",
        stack: ["TypeScript", "Docker"],
        repo: gh("freebuff-proxy"),
        image: "/img/ecosystem/freebuff.webp",
        pushedAt: "2026-11-25",
    },
    {
        id: "gpt-web-cf-make",
        name: "gpt-web-cf-make",
        summary: "GPT 网页端 token 续期和注册台, 带反代和代理池.",
        stack: ["Python"],
        repo: gh("gpt-web-cf-make"),
        image: "/img/ecosystem/gpt-web.webp",
        pushedAt: "2026-11-25",
    },
    {
        id: "hxlolis",
        name: "HXLoLis",
        summary: "博客的总库. 用子模块把主站、音乐、番剧数据和若干组件收在同一个工作区.",
        stack: ["Git"],
        repo: gh("HXLoLis"),
        image: "/img/ecosystem/cover-hxlolis.svg",
        pushedAt: "2026-11-15",
    },
    {
        id: "vscode-plugin-suite",
        name: "vscode-plugin-suite",
        summary: "几只 VS Code 扩展的统一构建和发布包. 成员写在 suite.json.",
        stack: ["TypeScript", "VS Code"],
        repo: gh("vscode-plugin-suite"),
        image: "/img/ecosystem/cover-vscode-plugin-suite.svg",
        pushedAt: "2026-07-26",
    },
    {
        id: "hengxin666",
        name: "HengXin666",
        summary: "GitHub 个人主页仓库. 用来生成 profile 上的卡片, 不是某个产品的运行时.",
        stack: ["TypeScript"],
        repo: gh("HengXin666"),
        image: "/img/ecosystem/profile.webp",
        pushedAt: "2026-11-28",
    },
    {
        id: "hx-aioa",
        name: "HX-AIOA",
        summary: "个人 All In One App: Web / 安卓端实时双工消息, 加上服务器与服务的探针指标. 后端是 Cloudflare Worker + Durable Object.",
        stack: ["TypeScript", "Cloudflare", "Android"],
        repo: gh("HX-AIOA"),
        pushedAt: "2026-11-29",
    },
    {
        id: "hx-cf-drive",
        name: "HX-CF-Drive",
        summary: "跑在 Cloudflare 免费额度上的 Telegram 网盘网关: Workers + D1 管目录, 文件分片存进 Telegram 私有频道, 带 Web 前端、REST API 和 WebDAV.",
        stack: ["TypeScript", "Cloudflare"],
        repo: gh("HX-CF-Drive"),
        demo: "https://hengxin666.github.io/HX-CF-Drive/",
        pushedAt: "2026-11-29",
    },
    {
        id: "hxoa",
        name: "hxoa",
        summary: "把本机工作区经 Cloudflare 隧道交给远端 AI 读写和执行命令: 本机跑 hxoad, 远端用 hxoa 客户端, 带本机管理面板.",
        stack: ["Go", "React"],
        repo: gh("hxoa"),
        pushedAt: "2026-11-28",
    },
];

export const edges: EcosystemEdge[] = [
    {
        from: "hx-pdf-app",
        to: "hxlibs",
        kind: "depends",
        evidence: "cpp-backend/cmake/install.cmake: add_subdirectory(lib/HXLibs), cpp-backend/lib/HXLibs 是拷进仓库的源码, 不是 git submodule",
    },
    {
        from: "hxloli",
        to: "hx-cdn-forge",
        kind: "depends",
        evidence: "package.json: \"hx-cdn-forge\": \"^2.3.0\", 由 src/utils/cdn/linkJsDelivr.ts 加载",
    },
    {
        from: "hx-ai-review",
        to: "hx-ui",
        kind: "depends",
        evidence: "cf-admin/package.json: \"@hx/ui\": \"github:HengXin666/HX-UI#768cc36\"",
    },
    {
        from: "hx-bcp",
        to: "hx-ui",
        kind: "depends",
        evidence: "apps/console-web/package.json, apps/hxcp-web/package.json: \"@hx/ui\" 取 HX-UI v0.1.2 release 的 tgz",
    },
    {
        from: "hx-aioa",
        to: "hx-ui",
        kind: "depends",
        evidence: "client/web/package.json: \"@hx/ui\" 取 HX-UI v2.12.0 release 的 tgz",
    },
    {
        from: "hx-cf-drive",
        to: "hx-ui",
        kind: "depends",
        evidence: "web/package.json: \"@hx/ui\": \"file:vendor/hx-ui-2.1.0.tgz\"",
    },
    {
        from: "bilibili-danmaku",
        to: "hx-ui",
        kind: "depends",
        evidence: "apps/web/package.json: \"@hx/ui\": \"file:vendor/hx-ui-2.6.0.tgz\"",
    },
    {
        from: "hx-bcp",
        to: "hx-pxy",
        kind: "depends",
        evidence: "packages/proxy/go.mod: module github.com/HengXin666/hx-pxy (源码拷进仓库)",
    },
    {
        from: "hx-workflows",
        to: "hx-git-db",
        kind: "depends",
        evidence: "bilibili-api/pyproject.toml: hx-git-db @ git+https://github.com/HengXin666/HX-Git-DB.git",
    },
    {
        from: "hx-recall",
        to: "hx-git-db",
        kind: "depends",
        evidence: "pyproject.toml: hx-git-db @ git+https://github.com/HengXin666/HX-Git-DB.git",
    },
    {
        from: "hx-recall",
        to: "hx-workflows",
        kind: "depends",
        evidence: "pyproject.toml: bilibili-api @ git+https://github.com/HengXin666/HX-Workflows.git#subdirectory=bilibili-api",
    },
    {
        from: "hx-recall",
        to: "hx-houtiku",
        kind: "depends",
        evidence: "pyproject.toml: hx-houtiku>=1.3.0 (包由 HX-HouTiKu/sdk/python 发布)",
    },
    {
        from: "hx-music",
        to: "hxlibs",
        kind: "submodule",
        evidence: ".gitmodules: libs/HXLibs, CMakeLists.txt: add_subdirectory(libs/HXLibs)",
    },
    {
        from: "hxlolis",
        to: "hx-workflows",
        kind: "submodule",
        evidence: ".gitmodules: components/HX-Workflows",
    },
    {
        from: "hxlolis",
        to: "hxloli-nagame",
        kind: "submodule",
        evidence: ".gitmodules: components/HXLoLi-NaGaMe",
    },
    {
        from: "hxlolis",
        to: "hx-memory",
        kind: "submodule",
        evidence: ".gitmodules: components/HX-Memory",
    },
    {
        from: "hxlolis",
        to: "hx-ui",
        kind: "submodule",
        evidence: ".gitmodules: components/HX-UI",
    },
    {
        from: "hxlolis",
        to: "hxloli",
        kind: "submodule",
        evidence: ".gitmodules: HXLoLi",
    },
    {
        from: "hxlolis",
        to: "hxloli-anime",
        kind: "submodule",
        evidence: ".gitmodules: HXLoLi-ANiMe",
    },
    {
        from: "hxlolis",
        to: "hxloli-music",
        kind: "submodule",
        evidence: ".gitmodules: HXLoLi-Music",
    },
    {
        from: "hxlolis",
        to: "hx-ai-review",
        kind: "submodule",
        evidence: ".gitmodules: components/HX-AI-Review",
    },
    {
        from: "hxlolis",
        to: "hx-datalock",
        kind: "submodule",
        evidence: ".gitmodules: utils/HX-DataLock",
    },
    {
        from: "hx-bcp",
        to: "hx-ai-review",
        kind: "workflow",
        evidence: ".github/workflows/hx-cr.yml: uses HengXin666/HX-AI-Review/.github/workflows/review.yml@v1",
    },
    {
        from: "hx-video-summary",
        to: "hx-workflows",
        kind: "workflow",
        evidence: ".github/workflows/bilibili-summary-hx.yml: 检出 HengXin666/HX-Workflows, 在 bilibili-api 目录里取 token、下载视频",
    },
    {
        from: "hxloli-music",
        to: "hx-cdn-forge",
        kind: "workflow",
        evidence: ".github/workflows/music-pipeline.yaml: npm install -g hx-cdn-forge, 用它的 hx-cdn-compress 切片压缩",
    },
    {
        from: "vscode-plugin-suite",
        to: "vscode-agent-view",
        kind: "workflow",
        evidence: "suite.json 列出 HengXin666/vscode-agent-view, .github/workflows/release.yml 检出后一起打包",
    },
    {
        from: "vscode-plugin-suite",
        to: "vscode-string-replacer",
        kind: "workflow",
        evidence: "suite.json 列出 HengXin666/vscode-string-replacer, .github/workflows/release.yml 检出后一起打包",
    },
    {
        from: "vscode-plugin-suite",
        to: "vscode-window-switch",
        kind: "workflow",
        evidence: "suite.json 列出 HengXin666/vscode-window-switch, .github/workflows/release.yml 检出后一起打包",
    },
    {
        from: "vscode-plugin-suite",
        to: "open-new-window",
        kind: "workflow",
        evidence: "suite.json 列出 HengXin666/open-new-window, .github/workflows/release.yml 检出后一起打包",
    },
    {
        from: "vscode-plugin-suite",
        to: "vscode-updater",
        kind: "workflow",
        evidence: ".github/workflows/release.yml: 检出 HengXin666/vscode-extension-github-updater 参与构建",
    },
    {
        from: "vscode-agent-view",
        to: "vscode-updater",
        kind: "workflow",
        evidence: ".github/workflows/release.yml: 检出 HengXin666/vscode-extension-github-updater 参与构建",
    },
    {
        from: "vscode-string-replacer",
        to: "vscode-updater",
        kind: "workflow",
        evidence: ".github/workflows/release.yml: 检出 HengXin666/vscode-extension-github-updater 参与构建",
    },
    {
        from: "vscode-window-switch",
        to: "vscode-updater",
        kind: "workflow",
        evidence: ".github/workflows/release.yml: 检出 HengXin666/vscode-extension-github-updater 参与构建",
    },
    {
        from: "open-new-window",
        to: "vscode-updater",
        kind: "workflow",
        evidence: ".github/workflows/release.yml: 检出 HengXin666/vscode-extension-github-updater 参与构建",
    },
    {
        from: "hxloli",
        to: "hxloli-anime",
        kind: "data",
        evidence: "src/utils/cdn/linkJsDelivr.ts: 经 jsDelivr / CF Worker 按 tag 拉 HXLoLi-ANiMe 的番剧数据和图片",
    },
    {
        from: "hxloli",
        to: "hxloli-music",
        kind: "data",
        evidence: "src/utils/cdn/linkJsDelivr.ts: 经 jsDelivr / CF Worker 按 tag 拉 HXLoLi-Music 的音乐、ASS 和字体",
    },
    {
        from: "hxloli",
        to: "hengxin666",
        kind: "data",
        evidence: "src/components/chart/WakaTimeChart/wakaData.ts: 经 jsDelivr 拉 HengXin666/HengXin666 的 data/history.json",
    },
    {
        from: "hengxin666",
        to: "hxloli-anime",
        kind: "data",
        evidence: ".github/workflows/[LoLi-Bot]_update.yaml: sparse 检出 HXLoLi-ANiMe 的 data/ANiMeIndex.json 与 data/anime, 生成追番卡片",
    },
    {
        from: "hxloli-anime",
        to: "hxloli",
        kind: "data",
        evidence: ".github/workflows/anime-pipeline.yaml: 读 HXLoLi 的 data/animeCdnVersion.ts, 清理旧 tag 时保留博客钉住的那个",
    },
    {
        from: "hxloli-nagame",
        to: "hxloli",
        kind: "data",
        evidence: "manifest.json: content_scripts 只匹配 hengxin666.github.io/HXLoLi/* 与 km.woa.qzz.io 等博客域名",
    },
    {
        from: "hxloli",
        to: "hxlolihub",
        kind: "fork",
        inferred: true,
        evidence: "docs/000-关于/index.md 写明\"本项目基于 HXLoLiHub\". GitHub 上不是 fork, 也没有包或子模块引用, 所以是推断",
    },
];

export const projectById: Record<string, EcosystemProject> = Object.fromEntries(
    projects.map((project) => [project.id, project]),
);

export type ProjectRelation = {
    otherId: string;
    kind: EdgeKind;
    inferred: boolean;
    evidence: string;
    /** out: 本仓库用到对方. in: 对方用到本仓库. */
    direction: "out" | "in";
};

/**
 * 某个仓库的全部邻边, 详情卡用它列出依赖与被依赖.
 */
export function relationsOf(id: string): ProjectRelation[] {
    const found: ProjectRelation[] = [];
    for (const edge of edges) {
        if (edge.from === id) {
            found.push({
                otherId: edge.to,
                kind: edge.kind,
                inferred: Boolean(edge.inferred),
                evidence: edge.evidence,
                direction: "out",
            });
        } else if (edge.to === id) {
            found.push({
                otherId: edge.from,
                kind: edge.kind,
                inferred: Boolean(edge.inferred),
                evidence: edge.evidence,
                direction: "in",
            });
        }
    }
    return found;
}
