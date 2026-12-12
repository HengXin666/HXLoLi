// 打开笔记页, 报渲染错误, 把每个块级组件截成 <前缀>-<主题>-<宽>-<n>.png, 每个 ## 节截成 <前缀>-<主题>-<宽>-s<n>.png
import { spawn, type ChildProcess } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { captureSections, countBlocks, findClipped, formatConsole } from "./render_sections.ts";

// 全站已知误报: Markdown 图片落在 <p> 里, MDXImg 渲染出 <div>. 只认组件栈里被标记的 <p> 直接包着 MDXImg 的那条
const IMG_IN_P = /cannot be a descendant of <p>[\s\S]*\n>\s*<p>\n\s*<MDXImg\b/;
// React 紧跟着报的配对警告, 自身不带组件栈, 只在上一条是 IMG_IN_P 时忽略
const IMG_IN_P_PAIR = /^<p> cannot contain a nested <div>/;
// 块级组件: KBNote 带 hxkb 类 (Red 和 Gold 不带), Explainer 带 hxe 类, 它的图表带 hxc 类. 只数最外层
const PANELS = ".hxkb, .hxe, .hxc";
// 视口宽: 1440 桌面, 390 手机 (按移动端模拟)
const WIDTH = Number(process.env.WIDTH ?? 1440);
const TIMEOUT_MS = 90_000;

const [url, prefix, theme = "dark", mdxFile] = process.argv.slice(2);
if (!url || !prefix || !["dark", "light"].includes(theme)) {
  console.error(
    "usage: node render_check.ts <url> <prefix> [dark|light] [index.md]",
  );
  process.exit(2);
}

// 网址不合法时 origin 不匹配任何资源, 由 Page.navigate 报错
const origin = URL.canParse(url) ? new URL(url).origin : "\0";
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));
const tmpRoot = fs.existsSync("/dev/shm") ? "/dev/shm" : os.tmpdir();
const profileDir = fs.mkdtempSync(path.join(tmpRoot, "render-check-"));
let chrome: ChildProcess | undefined;

// CHROME 优先, 否则取 Playwright 缓存里版本号最大的 chromium
function findChrome(): string {
  if (process.env.CHROME) return process.env.CHROME;
  const root = path.join(os.homedir(), ".cache/ms-playwright");
  const dirs = fs.existsSync(root)
    ? fs.readdirSync(root).filter((d) => /^chromium-\d+$/.test(d))
    : [];
  dirs.sort((a, b) => Number(b.split("-")[1]) - Number(a.split("-")[1]));
  for (const d of dirs) {
    const p = path.join(root, d, "chrome-linux64/chrome");
    if (fs.existsSync(p)) return p;
  }
  throw new Error(`no chromium-* under ${root}; set CHROME=/path/to/chrome`);
}

async function startChrome(): Promise<string> {
  const exe = findChrome();
  const proc = spawn(
    exe,
    [
      "--headless=new",
      "--no-sandbox",
      "--disable-gpu",
      "--hide-scrollbars",
      "--remote-debugging-port=0",
      `--user-data-dir=${profileDir}`,
      `--window-size=${WIDTH},1000`,
      "about:blank",
    ],
    { env: { ...process.env, TMPDIR: profileDir }, stdio: "ignore" },
  );
  chrome = proc;
  const portFile = path.join(profileDir, "DevToolsActivePort");
  let spawnError: Error | undefined;
  proc.once("error", (e) => {
    spawnError = e;
  });
  for (let i = 0; i < 50; i++) {
    if (spawnError)
      throw new Error(
        `cannot start Chrome (${spawnError.message}); set CHROME=/path/to/chrome`,
      );
    try {
      // 端口由 Chrome 自选, 写在 profile 的 DevToolsActivePort 第一行
      const port = fs.readFileSync(portFile, "utf8").split("\n")[0];
      const list = await (await fetch(`http://127.0.0.1:${port}/json`)).json();
      const ws = list.find((p: any) => p.type === "page")?.webSocketDebuggerUrl;
      if (ws) return ws;
    } catch {
      // Chrome 还没开始监听
    }
    await sleep(200);
  }
  throw new Error("Chrome gave no DevTools page within 10 s");
}

async function main(): Promise<number> {
  fs.mkdirSync(path.dirname(prefix), { recursive: true });
  const stale = `${path.basename(prefix)}-${theme}-${WIDTH}-`;
  for (const f of fs.readdirSync(path.dirname(prefix))) {
    if (f.startsWith(stale) && f.endsWith(".png"))
      fs.rmSync(path.join(path.dirname(prefix), f));
  }

  const sock = new WebSocket(await startChrome());
  await new Promise((resolve, reject) => {
    sock.onopen = resolve;
    sock.onerror = () => reject(new Error("DevTools WebSocket failed to open"));
  });
  let seq = 0;
  const pending = new Map<number, any>();
  const waiters = new Map<string, () => void>();
  const logs: string[] = [];
  sock.onmessage = (m) => {
    const d = JSON.parse(String(m.data));
    const p = d.id ? pending.get(d.id) : undefined;
    if (p) {
      pending.delete(d.id);
      if (d.error) p.reject(new Error(`CDP: ${d.error.message}`));
      else p.resolve(d.result);
    }
    waiters.get(d.method)?.();
    if (d.method === "Runtime.exceptionThrown") {
      const ex = d.params.exceptionDetails;
      logs.push(String(ex.exception?.description ?? ex.text).slice(0, 300));
    }
    if (d.method === "Runtime.consoleAPICalled" && d.params.type === "error")
      logs.push(formatConsole(d.params.args));
    // 只报本站资源加载失败, 外链 CDN 和本机别的服务不归这篇管
    const e = d.method === "Log.entryAdded" ? d.params.entry : undefined;
    if (e?.level === "error" && e.url?.startsWith(origin))
      logs.push(`${e.text} ${e.url}`);
  };
  const send = (method: string, params = {}) =>
    new Promise<any>((resolve, reject) => {
      const id = ++seq;
      pending.set(id, { resolve, reject });
      sock.send(JSON.stringify({ id, method, params }));
    });
  const evaluate = async (expression: string) => {
    const r = await send("Runtime.evaluate", {
      expression,
      returnByValue: true,
      awaitPromise: true,
    });
    if (r.exceptionDetails)
      throw new Error(
        `evaluate: ${r.exceptionDetails.exception?.description ?? r.exceptionDetails.text}`,
      );
    return r.result.value;
  };
  const once = (method: string) =>
    new Promise<void>((r) => waiters.set(method, r));

  await send("Page.enable");
  await send("Runtime.enable");
  await send("Log.enable");
  await send("Emulation.setDeviceMetricsOverride", {
    width: WIDTH,
    height: 1000,
    deviceScaleFactor: 1,
    mobile: WIDTH < 600,
  });
  // 主题在页面脚本运行前写进 localStorage, React 的 colorMode 状态才会跟着变
  await send("Page.addScriptToEvaluateOnNewDocument", {
    source: `try { localStorage.setItem('theme', '${theme}') } catch {}`,
  });
  const loaded = once("Page.loadEventFired");
  const nav = await send("Page.navigate", { url });
  if (nav.errorText) throw new Error(`navigate: ${nav.errorText}`);
  await loaded;
  // 第一次访问时 dev server 现编页面, 等到正文标题出来
  for (let i = 0; i < 60; i++) {
    if (await evaluate(`!!document.querySelector('article h1')`)) break;
    await sleep(500);
  }
  await sleep(1500);
  const appliedTheme = await evaluate(
    `document.documentElement.getAttribute('data-theme')`,
  );

  const page = await evaluate(`(() => {
    const article = document.querySelector('article');
    const root = article ? null : document.querySelector('main') ?? document.body;
    // 截图时藏起固定导航栏, 免得盖住高面板的顶部
    const css = document.createElement('style');
    css.textContent = '.navbar { visibility: hidden !important; }';
    document.head.append(css);
    return {
      h1: document.querySelector('article h1')?.textContent ?? null,
      notFound: /Page Not Found|找不到页面/.test(document.title + ' ' + (root?.innerText ?? '')),
      boundary: !!root && /This page crashed|Try again|页面已崩溃/.test(root.innerText),
      mermaid: [...document.querySelectorAll('svg[aria-roledescription=error], .mermaid')]
        .filter((e) => /Syntax error|error-text|Parse error/.test(e.outerHTML)).length,
      kinds: [...document.querySelectorAll('${PANELS}')]
        .filter((e) => !e.parentElement?.closest('${PANELS}'))
        .map((e) => [...e.classList].find((c) => /^(hxkb|hxe|hxc)-/.test(c) && !['hxkb-panel', 'hxe-card'].includes(c)) ?? e.classList[0]),
    };
  })()`);

  let n = 0;
  const skipped: string[] = [];
  for (let i = 0; i < page.kinds.length; i++) {
    const rect = await evaluate(`(async () => {
      const e = [...document.querySelectorAll('${PANELS}')]
        .filter((x) => !x.parentElement?.closest('${PANELS}'))[${i}];
      const imgs = [...e.querySelectorAll('img')];
      imgs.forEach((img) => (img.loading = 'eager'));
      e.scrollIntoView({ block: 'center' });
      await Promise.all(imgs.map((img) => img.decode().catch(() => {})));
      await new Promise((r) => setTimeout(r, 300));
      const b = e.getBoundingClientRect();
      return [b.x, b.y + scrollY, b.width, b.height];
    })()`);
    const [x, y, width, height] = rect;
    if (width < 50 || height < 30) {
      skipped.push(
        `${i}:${page.kinds[i]} ${Math.round(width)}x${Math.round(height)}`,
      );
      continue;
    }
    const shot = await send("Page.captureScreenshot", {
      format: "png",
      captureBeyondViewport: true,
      clip: { x, y, width, height, scale: 1 },
    });
    fs.writeFileSync(
      `${prefix}-${theme}-${WIDTH}-${n++}.png`,
      Buffer.from(shot.data, "base64"),
    );
  }

  const s = await captureSections(evaluate, send, (k, png) =>
    fs.writeFileSync(`${prefix}-${theme}-${WIDTH}-s${k}.png`, png),
  );
  const clipped = await findClipped(evaluate, PANELS);

  const ignored: string[] = [];
  const rest: string[] = [];
  logs.forEach((l, i) => {
    const pair = IMG_IN_P_PAIR.test(l) && IMG_IN_P.test(logs[i - 1] ?? "");
    (IMG_IN_P.test(l) || pair ? ignored : rest).push(l.slice(0, 300));
  });
  const expected = mdxFile ? countBlocks(mdxFile) : null;
  const panels = page.kinds.length;
  const errors = [
    ...(page.notFound ? ["404 page"] : []),
    ...(page.h1 ? [] : ["no article h1 after 30 s"]),
    ...(page.boundary ? ["error boundary"] : []),
    ...(page.mermaid ? [`mermaid x${page.mermaid}`] : []),
    ...(appliedTheme === theme
      ? []
      : [`theme is ${appliedTheme}, wanted ${theme}`]),
    ...(skipped.length ? [`skipped panels: ${skipped.join(", ")}`] : []),
    ...(clipped.length ? [`clipped labels: ${clipped.join(" | ")}`] : []),
    ...(expected !== null && expected !== panels
      ? [`panels ${panels}, index.md has ${expected} block components`]
      : []),
    ...rest,
  ];
  console.log(
    JSON.stringify({
      url,
      h1: page.h1,
      theme: appliedTheme,
      panels,
      expected,
      width: WIDTH,
      shots: n,
      sections: s,
      kinds: page.kinds,
      skipped,
      errors,
      ignored,
    }),
  );
  sock.close();
  return errors.length ? 1 : 0;
}

async function cleanup(): Promise<void> {
  if (chrome && chrome.exitCode === null && chrome.pid) {
    const exited = new Promise((r) => chrome!.once("exit", r));
    chrome.kill();
    await Promise.race([exited, sleep(3000)]);
  }
  fs.rmSync(profileDir, { recursive: true, force: true });
}

const timer = setTimeout(async () => {
  console.error(`render_check: timed out after ${TIMEOUT_MS / 1000} s`);
  await cleanup();
  process.exit(3);
}, TIMEOUT_MS);

let code = 2;
try {
  code = await main();
} catch (e) {
  console.error(`render_check: ${(e as Error).message}`);
} finally {
  clearTimeout(timer);
  await cleanup();
}
process.exit(code);
