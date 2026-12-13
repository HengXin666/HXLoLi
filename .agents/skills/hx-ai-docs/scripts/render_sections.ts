// render_check 的辅助: 数块级组件, 格式化控制台, 按 ## 节截图, 找组件里被截断的标签
import fs from "node:fs";

// index.md 里顶格写的块级组件. SeqDiagram, ChatTerm 只放在 Stepper 的 stage 里, 不单独算
const BLOCKS =
  "Lead|Stats|Layers|Fork|Flow|Compare|Evidence|Apply|Boundary|Figure|Chart|" +
  "Hook|Takeaway|AnalogyCard|Fold|Recall|DiagramSlot|Stepper|CompareMatrix|LayerPicker|BarCompare|Bullet|Video|HtmlDemo";

// React 用 %s 格式串报警告, 先代入参数再匹配, 组件栈在参数里, 不截断
export function formatConsole(args: any[]): string {
  const vals = args.map((a) => String(a.value ?? a.description ?? ""));
  let first = vals.shift() ?? "";
  first = first.replace(/%[sdoOi]/g, () => vals.shift() ?? "");
  return [first, ...vals].join(" ");
}

// index.md 里顶格的块级组件开标签数, 代码块, 行内代码和嵌在别的组件 props 里的不算
export function countBlocks(file: string): number {
  const src = fs
    .readFileSync(file, "utf8")
    .replace(/^(```|~~~)[\s\S]*?^\1/gm, "")
    .replace(/`[^`\n]*`/g, "");
  return src.match(new RegExp(`^<(${BLOCKS})\\b`, "gm"))?.length ?? 0;
}

type Evaluate = (expression: string) => Promise<any>;
type Send = (method: string, params?: object) => Promise<any>;

// 每个 ## 节一张: 从这个 h2 到下一个 h2 (或正文末尾), 看一节读下来是否讲清楚. 返回截了几张
export async function captureSections(
  evaluate: Evaluate,
  send: Send,
  save: (k: number, png: Buffer) => void,
): Promise<number> {
  const rects: number[][] = await evaluate(`(() => {
    const body = document.querySelector('article .markdown') ?? document.querySelector('article');
    if (!body) return [];
    const box = body.getBoundingClientRect();
    const hs = [...body.querySelectorAll('h2')];
    const top = (e) => e.getBoundingClientRect().top + scrollY - 8;
    return hs.map((h, i) => {
      const end = i + 1 < hs.length ? top(hs[i + 1]) : box.bottom + scrollY;
      return [box.x, top(h), box.width, end - top(h)];
    });
  })()`);
  let k = 0;
  for (const [x, y, width, height] of rects) {
    if (width < 50 || height < 30) continue;
    const shot = await send("Page.captureScreenshot", {
      format: "png",
      captureBeyondViewport: true,
      clip: { x, y, width, height, scale: 1 },
    });
    save(k++, Buffer.from(shot.data, "base64"));
  }
  return k;
}

// 组件里 overflow 藏起来或打省略号, 字比框宽的元素. 横向滚动容器和只给读屏的标签 (1px 加 clip, 如 Takeaway 的 "结论") 不算. 返回每处的前 40 字
export async function findClipped(evaluate: Evaluate, panels: string): Promise<string[]> {
  return evaluate(`[...document.querySelectorAll('${panels}')]
    .flatMap((p) => [p, ...p.querySelectorAll('*')])
    .filter((e) => {
      if (!(e instanceof HTMLElement) || !e.innerText?.trim()) return false;
      const cs = getComputedStyle(e);
      const srOnly = (cs.position === 'absolute' && e.clientWidth <= 1 && e.clientHeight <= 1)
        || /rect\\(0(px)?,? 0(px)?,? 0(px)?,? 0(px)?\\)/.test(cs.clip) || cs.clipPath === 'inset(50%)';
      if (srOnly) return false;
      const hides = ['hidden', 'clip'].includes(cs.overflowX) || cs.textOverflow === 'ellipsis';
      return hides && e.scrollWidth > e.clientWidth + 1 && e.clientWidth > 0;
    })
    .map((e) => e.innerText.trim().slice(0, 40))`);
}
