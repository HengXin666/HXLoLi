/**
 * 仓库依赖图的分层布局 (简化的 Sugiyama), 纯函数, 不依赖 DOM.
 *
 * 步骤: 去环 -> 最长路径分层 -> 长边插入虚拟点 -> 重心法排序 (上下来回扫, 留交叉最少的一次) -> 纵坐标松弛.
 * 方向: 从左往右. 一条边 from (使用方) -> to (提供方), 提供方在右; 没有出边的仓库都在最右一列.
 * 输出全是确定的数字, 同样的输入每次得到同样的位置.
 */

export type LayoutInput = {
    nodes: { id: string; width: number }[];
    edges: { id: string; from: string; to: string }[];
};

export type LaidNode = { id: string; x: number; y: number; width: number; height: number; layer: number };

export type LaidEdge = {
    id: string;
    from: string;
    to: string;
    /** 去环时被反向的边: 图上从右往左画, 箭头仍指向 to. */
    reversed: boolean;
    /** SVG path 的 d. */
    d: string;
    /** 箭头尖端, 用来放 marker 以外的命中判断 (目前只做调试). */
    tip: { x: number; y: number };
};

export type Layout = { nodes: LaidNode[]; edges: LaidEdge[]; width: number; height: number };

export type LayoutOptions = {
    nodeHeight: number;
    /** 列与列之间留给连线的水平距离. */
    columnGap: number;
    /** 同一列两个仓库之间的最小竖直间隔. */
    rowGap: number;
    /** 虚拟点 (长边经过的点) 与旁边元素的最小间隔. */
    dummyGap: number;
    padding: number;
    /** 两个连通分量之间的竖直间隔. */
    componentGap: number;
};

const DEFAULTS: LayoutOptions = { nodeHeight: 26, columnGap: 72, rowGap: 10, dummyGap: 8, padding: 12, componentGap: 28 };

type Item = { key: string; real: boolean; layer: number; width: number; height: number; y: number };

export function layoutDag (input: LayoutInput, opts: Partial<LayoutOptions> = {}): Layout {
    const o = { ...DEFAULTS, ...opts };
    const ids = input.nodes.map((n) => n.id);
    const widthOf = new Map(input.nodes.map((n) => [n.id, n.width]));

    // 1. 去环: 按 edges 的先后逐条加入, 会成环的那条反向. 所以同一对仓库互相引用时, 写在后面的那条被反向.
    const acc = new Map<string, string[]>(ids.map((id) => [id, []]));
    const reaches = (s: string, t: string): boolean => {
        const seen = new Set<string>([s]);
        const stack = [s];
        while (stack.length) {
            const v = stack.pop()!;
            if (v === t) return true;
            for (const w of acc.get(v)!) if (!seen.has(w)) { seen.add(w); stack.push(w); }
        }
        return false;
    };
    const reversed = new Set<string>();
    for (const e of input.edges) {
        if (reaches(e.to, e.from)) {
            reversed.add(e.id);
            acc.get(e.to)!.push(e.from);
        } else {
            acc.get(e.from)!.push(e.to);
        }
    }

    // 去环后的有向边: a 在左, b 在右
    const dag = input.edges.map((e) => (reversed.has(e.id)
        ? { id: e.id, a: e.to, b: e.from }
        : { id: e.id, a: e.from, b: e.to }));

    // 2. 分层: h(v) = 到出度为 0 的点的最长路径; 列号 = maxH - h, 提供方在最右.
    const succ = new Map<string, string[]>(ids.map((id) => [id, []]));
    for (const e of dag) succ.get(e.a)!.push(e.b);
    const h = new Map<string, number>();
    const height = (v: string): number => {
        const cached = h.get(v);
        if (cached !== undefined) return cached;
        let best = 0;
        for (const w of succ.get(v)!) best = Math.max(best, height(w) + 1);
        h.set(v, best);
        return best;
    };
    ids.forEach(height);
    const maxH = Math.max(0, ...ids.map((id) => h.get(id)!));
    const layerOf = new Map(ids.map((id) => [id, maxH - h.get(id)!]));
    // 只有入边的点 (纯使用方) 往右收: 放到它最左的提供方的左边一列, 减少长边.
    for (const id of ids) {
        const targets = succ.get(id)!;
        const hasIn = dag.some((e) => e.b === id);
        if (!hasIn && targets.length > 0) {
            const nearest = Math.min(...targets.map((t) => layerOf.get(t)!)) - 1;
            layerOf.set(id, Math.max(layerOf.get(id)!, nearest));
        }
    }

    // 3. 长边拆段, 每跨一列插一个虚拟点.
    const items = new Map<string, Item>();
    for (const id of ids) {
        items.set(id, { key: id, real: true, layer: layerOf.get(id)!, width: widthOf.get(id)!, height: o.nodeHeight, y: 0 });
    }
    const chains = new Map<string, string[]>(); // 边 id -> 从左到右经过的 key
    const segs: { u: string; v: string }[] = [];
    for (const e of dag) {
        const la = layerOf.get(e.a)!;
        const lb = layerOf.get(e.b)!;
        const chain = [e.a];
        for (let l = la + 1; l < lb; l++) {
            const key = `~${e.id}~${l}`;
            items.set(key, { key, real: false, layer: l, width: 0, height: 0, y: 0 });
            chain.push(key);
        }
        chain.push(e.b);
        for (let i = 0; i + 1 < chain.length; i++) segs.push({ u: chain[i], v: chain[i + 1] });
        chains.set(e.id, chain);
    }
    const layerCount = maxH + 1;
    const left = new Map<string, string[]>();
    const right = new Map<string, string[]>();
    for (const k of items.keys()) {
        left.set(k, []);
        right.set(k, []);
    }
    for (const s of segs) {
        right.get(s.u)!.push(s.v);
        left.get(s.v)!.push(s.u);
    }

    // 4. 连通分量: 每个分量单独排序、单独定纵坐标, 再自上而下叠放, 大的在上. 分量之间不会互相穿插.
    const und = (k: string) => [...left.get(k)!, ...right.get(k)!];
    const comps: string[][] = [];
    const seen = new Set<string>();
    for (const id of ids) {
        if (seen.has(id)) continue;
        // 分量内按 DFS 先后给初始顺序, 让相连的仓库一开始就挨着
        const keys: string[] = [];
        const stack = [id];
        while (stack.length) {
            const k = stack.pop()!;
            if (seen.has(k)) continue;
            seen.add(k);
            keys.push(k);
            for (const n of und(k).slice().reverse()) if (!seen.has(n)) stack.push(n);
        }
        comps.push(keys);
    }
    comps.sort((p, q) => q.filter((k) => items.get(k)!.real).length - p.filter((k) => items.get(k)!.real).length);

    const pos = new Map<string, number>();
    const setPos = (ls: string[][]) => ls.forEach((L) => L.forEach((k, i) => pos.set(k, i)));
    const crossings = (ls: string[][]): number => {
        setPos(ls);
        let c = 0;
        for (let l = 0; l + 1 < ls.length; l++) {
            const es: [number, number][] = [];
            for (const u of ls[l]) for (const v of right.get(u)!) es.push([pos.get(u)!, pos.get(v)!]);
            for (let i = 0; i < es.length; i++) {
                for (let j = i + 1; j < es.length; j++) {
                    if ((es[i][0] - es[j][0]) * (es[i][1] - es[j][1]) < 0) c++;
                }
            }
        }
        return c;
    };
    // 重心法: 按相邻列邻居的平均序号排, 平局保持原顺序
    const sweep = (ls: string[][], down: boolean): string[][] => {
        const next = ls.map((L) => L.slice());
        setPos(next);
        const all = [...Array(layerCount).keys()];
        const range = down ? all.slice(1) : all.reverse().slice(1);
        for (const l of range) {
            const ref = down ? left : right;
            const bary = new Map<string, number>();
            next[l].forEach((k, i) => {
                const ns = ref.get(k)!;
                bary.set(k, ns.length ? ns.reduce((sum, n) => sum + pos.get(n)!, 0) / ns.length : i);
            });
            next[l].sort((p, q) => (bary.get(p)! - bary.get(q)!) || (pos.get(p)! - pos.get(q)!));
            next[l].forEach((k, i) => pos.set(k, i));
        }
        return next;
    };
    const gapBetween = (p: Item, q: Item) => (p.real && q.real ? o.rowGap : o.dummyGap);
    const center = (it: Item) => it.y + it.height / 2;
    // 一列内保持顺序和最小间距: 自上而下推开, 自下而上推回, 取平均后再推开一次
    const pack = (L: string[]) => {
        const its = L.map((k) => items.get(k)!);
        const want = its.map((it) => it.y);
        const down = want.slice();
        for (let i = 1; i < its.length; i++) {
            down[i] = Math.max(down[i], down[i - 1] + its[i - 1].height + gapBetween(its[i - 1], its[i]));
        }
        const up = want.slice();
        for (let i = its.length - 2; i >= 0; i--) {
            up[i] = Math.min(up[i], up[i + 1] - its[i].height - gapBetween(its[i], its[i + 1]));
        }
        const mid = its.map((_, i) => (down[i] + up[i]) / 2);
        for (let i = 1; i < its.length; i++) {
            mid[i] = Math.max(mid[i], mid[i - 1] + its[i - 1].height + gapBetween(its[i - 1], its[i]));
        }
        its.forEach((it, i) => { it.y = mid[i]; });
    };

    let top = o.padding;
    for (const keys of comps) {
        const rank = new Map(keys.map((k, i) => [k, i]));
        let ls: string[][] = Array.from({ length: layerCount }, () => []);
        for (const k of keys) ls[items.get(k)!.layer].push(k);
        for (const L of ls) L.sort((p, q) => rank.get(p)! - rank.get(q)!);
        let best = ls;
        let bestC = crossings(ls);
        for (let i = 0; i < 24 && bestC > 0; i++) {
            ls = sweep(ls, i % 2 === 0);
            const c = crossings(ls);
            if (c < bestC) {
                best = ls;
                bestC = c;
            }
        }
        ls = best;

        // 5. 纵坐标: 先紧排, 再反复向相邻列邻居的平均高度靠拢, 每次靠拢后 pack.
        for (const L of ls) {
            let y = 0;
            L.forEach((k, i) => {
                const it = items.get(k)!;
                if (i > 0) y += gapBetween(items.get(L[i - 1])!, it);
                it.y = y;
                y += it.height;
            });
        }
        for (let iter = 0; iter < 40; iter++) {
            const all = [...Array(layerCount).keys()];
            const order = iter % 2 === 0 ? all : all.reverse();
            for (const l of order) {
                for (const k of ls[l]) {
                    const it = items.get(k)!;
                    const ns = und(k).map((n) => items.get(n)!);
                    if (!ns.length) continue;
                    it.y = ns.reduce((sum, n) => sum + center(n), 0) / ns.length - it.height / 2;
                }
                pack(ls[l]);
            }
        }
        const cs = keys.map((k) => items.get(k)!);
        const minY = Math.min(...cs.map((it) => it.y));
        const maxY = Math.max(...cs.map((it) => it.y + it.height));
        for (const it of cs) it.y = it.y - minY + top;
        top += maxY - minY + o.componentGap;
    }

    // 6. 横坐标: 每列宽度取列内最宽的仓库, 仓库在列内左对齐.
    const colWidth = Array.from({ length: layerCount }, () => 0);
    for (const it of items.values()) colWidth[it.layer] = Math.max(colWidth[it.layer], it.width);
    const colX: number[] = [];
    let x = o.padding;
    for (let l = 0; l < layerCount; l++) {
        colX.push(x);
        x += colWidth[l] + (l + 1 < layerCount ? o.columnGap : 0);
    }
    const totalW = x + o.padding;
    const totalH = Math.max(...[...items.values()].map((it) => it.y + it.height)) + o.padding;

    const nodes: LaidNode[] = ids.map((id) => {
        const it = items.get(id)!;
        return { id, x: colX[it.layer], y: it.y, width: it.width, height: it.height, layer: it.layer };
    });
    const nodeAt = new Map(nodes.map((n) => [n.id, n]));

    // 端口: 一个仓库连出 (或连入) 多条线时, 线头沿右边 (左边) 均匀分开, 按另一端的高度排, 箭头不叠在一起.
    const outPort = new Map<string, number>();
    const inPort = new Map<string, number>();
    const yOf = (k: string) => {
        const it = items.get(k)!;
        return it.real ? it.y + it.height / 2 : it.y;
    };
    const spread = (node: string, list: { id: string; other: string }[], into: Map<string, number>) => {
        const it = items.get(node)!;
        list.sort((p, q) => yOf(p.other) - yOf(q.other));
        const span = Math.min(it.height - 8, (list.length - 1) * 4);
        list.forEach((x, i) => {
            const t = list.length === 1 ? 0.5 : i / (list.length - 1);
            into.set(x.id, it.y + it.height / 2 - span / 2 + span * t);
        });
    };
    const outs = new Map<string, { id: string; other: string }[]>();
    const ins = new Map<string, { id: string; other: string }[]>();
    for (const [eid, chain] of chains) {
        const a = chain[0];
        const b = chain[chain.length - 1];
        if (!outs.has(a)) outs.set(a, []);
        if (!ins.has(b)) ins.set(b, []);
        outs.get(a)!.push({ id: eid, other: chain[1] });
        ins.get(b)!.push({ id: eid, other: chain[chain.length - 2] });
    }
    for (const [k, list] of outs) spread(k, list, outPort);
    for (const [k, list] of ins) spread(k, list, inPort);

    // 7. 连线: 从左端仓库的右边出发, 经过各虚拟点 (在列内居中), 到右端仓库的左边; 段与段之间用水平切线的三次贝塞尔.
    const edges: LaidEdge[] = input.edges.map((e) => {
        const chain = chains.get(e.id)!;
        const pts = chain.map((k, i) => {
            const it = items.get(k)!;
            if (it.real) {
                const n = nodeAt.get(k)!;
                const port = (i === 0 ? outPort : inPort).get(e.id)!;
                return { x: i === 0 ? n.x + n.width : n.x, y: port };
            }
            return { x: colX[it.layer] + colWidth[it.layer] / 2, y: it.y };
        });
        // 虚拟点穿过一整列: 进出两个点, 列内走直线
        const path: { x: number; y: number }[] = [];
        pts.forEach((p, i) => {
            const it = items.get(chain[i])!;
            if (!it.real) {
                const l = it.layer;
                path.push({ x: colX[l], y: p.y }, { x: colX[l] + colWidth[l], y: p.y });
            } else {
                path.push(p);
            }
        });
        const isRev = reversed.has(e.id);
        if (isRev) path.reverse(); // 从 from 画到 to
        let d = `M${r(path[0].x)},${r(path[0].y)}`;
        for (let i = 1; i < path.length; i++) {
            const a = path[i - 1];
            const b = path[i];
            if (Math.abs(a.y - b.y) < 0.5) {
                d += ` L${r(b.x)},${r(b.y)}`;
            } else {
                const mx = (a.x + b.x) / 2;
                d += ` C${r(mx)},${r(a.y)} ${r(mx)},${r(b.y)} ${r(b.x)},${r(b.y)}`;
            }
        }
        const tip = path[path.length - 1];
        return { id: e.id, from: e.from, to: e.to, reversed: isRev, d, tip };
    });

    return { nodes, edges, width: Math.ceil(totalW), height: Math.ceil(totalH) };
}

const r = (n: number) => Math.round(n * 10) / 10;

