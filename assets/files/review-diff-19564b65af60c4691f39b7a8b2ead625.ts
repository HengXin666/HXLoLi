// 审查 Agent 的 diff 视图: 解析 unified diff, 渲染行号写死的页面, 再审时画 Transitional Diff,
// 校验模型的结束状态, 把它翻成一次 GitHub pending review 的 GraphQL 调用序列.
// 只用 Node 内置能力, Node 22.18+ 直接 `node review-diff.ts` 跑自测.
import { pathToFileURL } from 'node:url';

export type Kind = ' ' | '+' | '-';
export type Line = { kind: Kind; text: string; oldNo?: number; newNo?: number };
export type Hunk = { oldStart: number; oldLen: number; newStart: number; newLen: number; section: string; lines: Line[] };
export type Op = 'Modifying' | 'Adding' | 'Deleting' | 'Renaming';
export type FileDiff = { op: Op; oldPath: string; newPath: string; hunks: Hunk[] };

// ---------- 1. unified diff -> PatchSet / 文件 / hunk ----------
export function parseUnified(text: string): FileDiff[] {
  const files: FileDiff[] = [];
  let f: FileDiff | undefined;
  let h: Hunk | undefined;
  let o = 0, n = 0;
  for (const raw of text.split('\n')) {
    let m: RegExpExecArray | null;
    if ((m = /^diff --git a\/(.+) b\/(.+)$/.exec(raw))) {
      f = { op: 'Modifying', oldPath: m[1], newPath: m[2], hunks: [] };
      files.push(f); h = undefined; continue;
    }
    if (!f) continue;
    if (!h) {
      if (raw.startsWith('new file mode')) f.op = 'Adding';
      else if (raw.startsWith('deleted file mode')) f.op = 'Deleting';
      else if (raw.startsWith('rename from ')) { f.op = 'Renaming'; f.oldPath = raw.slice(12); }
      else if (raw.startsWith('rename to ')) f.newPath = raw.slice(10);
    }
    if ((m = /^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@ ?(.*)$/.exec(raw))) {
      h = { oldStart: +m[1], oldLen: m[2] === undefined ? 1 : +m[2], newStart: +m[3], newLen: m[4] === undefined ? 1 : +m[4], section: m[5], lines: [] };
      f.hunks.push(h); o = h.oldStart; n = h.newStart; continue;
    }
    if (!h || raw.startsWith('\\')) continue;
    const kind = raw[0] as Kind;
    if (kind === ' ') h.lines.push({ kind, text: raw.slice(1), oldNo: o++, newNo: n++ });
    else if (kind === '+') h.lines.push({ kind, text: raw.slice(1), newNo: n++ });
    else if (kind === '-') h.lines.push({ kind, text: raw.slice(1), oldNo: o++ });
  }
  return files;
}

// ---------- 2. 渲染: 行号写死, 删行 ...., @ 和行号列同宽, 分隔符紧贴代码 ----------
const SEP: Record<Kind, string> = { ' ': '|', '+': '+', '-': '-' };
const width = (f: FileDiff) => Math.max(1, ...f.hunks.flatMap((h) => h.lines.map((l) => String(l.newNo ?? '').length)));
export const fileHeading = (f: FileDiff) =>
  f.op === 'Renaming' ? `Renaming "${f.oldPath}" to "${f.newPath}"` : `${f.op} "${f.op === 'Deleting' ? f.oldPath : f.newPath}"`;

export function renderHunk(h: Hunk, w: number): string[] {
  const out = ['@'.repeat(w) + (h.section ? ' ' + h.section : '')];
  for (const l of h.lines) {
    const col = l.kind === '-' ? '.'.repeat(w) : String(l.newNo).padStart(w);
    out.push(`${col} ${SEP[l.kind]}${l.text}`);
  }
  return out;
}

// 可评注的行: path -> (新文件行号 -> hunk 键). 渲染页上带行号的行才进这张表
export type Anchors = Map<string, Map<number, string>>;
function addAnchors(a: Anchors, path: string, h: Hunk, key: string) {
  const m = a.get(path) ?? new Map<number, string>();
  for (const l of h.lines) if (l.newNo !== undefined) m.set(l.newNo, key);
  a.set(path, m);
}

export function renderFirstRound(files: FileDiff[]): { text: string; anchors: Anchors } {
  const anchors: Anchors = new Map();
  const blocks = files.map((f) => {
    const w = width(f);
    const lines = [fileHeading(f)];
    f.hunks.forEach((h, i) => {
      lines.push(...renderHunk(h, w));
      if (f.op !== 'Deleting') addAnchors(anchors, f.newPath, h, `${f.newPath}#${i}`);
    });
    return lines.join('\n');
  });
  return { text: blocks.join('\n\n'), anchors };
}

// ---------- 3. 再审: 两版都相对 PR 基线, hunk 分 Hunk / superseded / new ----------
export type Status = 'open' | 'resolved' | 'collapsed';
export type Comment = { commentId: number; author: string; body: string };
// commit 与 line 取讨论串首条评论的 originalCommit 与 originalLine; diffHunk 是 GitHub API 给的 raw diff
export type Thread = { threadId: string; path: string; commit: string; line: number; status: Status; diffHunk: string; comments: Comment[] };
type Variant = { label: 'Hunk' | 'Hunk (superseded)' | 'Hunk (new)'; hunk: Hunk; w: number; threads: Thread[] };

const baseEnd = (h: Hunk) => h.oldStart + Math.max(h.oldLen, 1);
const overlaps = (a: Hunk, b: Hunk) => a.oldStart < baseEnd(b) && b.oldStart < baseEnd(a);
const sameHunk = (a: Hunk, b: Hunk) =>
  a.oldStart === b.oldStart && a.oldLen === b.oldLen && a.lines.length === b.lines.length &&
  a.lines.every((l, i) => l.kind === b.lines[i].kind && l.text === b.lines[i].text);
const statusTag = (s: Status) => (s === 'resolved' ? ' (marked resolved)' : s === 'collapsed' ? ' (marked collapsed)' : '');

function renderComments(t: Thread, withLine: boolean): string[] {
  return t.comments.flatMap((c, i) => [
    i === 0 ? `-- from ${c.author} (comment ${c.commentId}${withLine ? `, line ${t.line}` : ''})` : `-- from ${c.author}`,
    ...c.body.split('\n').map((s) => '    ' + s),
  ]);
}

export function renderReReview(
  prev: FileDiff[], cur: FileDiff[], threads: Thread[], prevHead: string, head: string,
): { text: string; anchors: Anchors; threads: Map<number, Thread> } {
  const anchors: Anchors = new Map();
  const byId = new Map<number, Thread>();
  for (const t of threads) byId.set(t.comments[0].commentId, t);
  const paths = [...new Set([...prev.map((f) => f.newPath), ...cur.map((f) => f.newPath)])];
  const placed = new Set<Thread>();
  const blocks: string[] = [];
  for (const path of paths) {
    const pf = prev.find((f) => f.newPath === path);
    const cf = cur.find((f) => f.newPath === path);
    const variants: Variant[] = [];
    const used = new Set<Hunk>();
    const pw = pf ? width(pf) : 1, cw = cf ? width(cf) : 1;
    for (const h of cf?.hunks ?? []) {
      const twin = pf?.hunks.find((p) => !used.has(p) && sameHunk(p, h));
      if (twin) used.add(twin);
      variants.push({ label: twin ? 'Hunk' : 'Hunk (new)', hunk: h, w: cw, threads: [] });
    }
    for (const p of pf?.hunks ?? []) if (!used.has(p)) variants.push({ label: 'Hunk (superseded)', hunk: p, w: pw, threads: [] });
    // 按基线位置排; 同一处的 superseded 排在替代它的 new 前面
    variants.sort((a, b) => a.hunk.oldStart - b.hunk.oldStart || (a.label === 'Hunk (superseded)' ? -1 : 1));
    // 讨论串挂到它当时所在的 hunk 上: 在上次审查的 head 上评的, 找旧版 hunk; 在当前 head 上评的, 找新版 hunk
    for (const t of threads.filter((x) => x.path === path)) {
      const inPrev = (h: Hunk) => h.lines.some((l) => l.newNo === t.line);
      let v: Variant | undefined;
      if (t.commit === prevHead && pf) {
        const ph = pf.hunks.find(inPrev);
        if (ph) v = variants.find((x) => x.hunk === ph) ??
          variants.find((x) => x.label === 'Hunk' && sameHunk(x.hunk, ph));
      } else if (t.commit === head && cf) {
        const ch = cf.hunks.find(inPrev);
        v = variants.find((x) => x.hunk === ch);
      }
      if (v) { v.threads.push(t); placed.add(t); }
    }
    if (cf || pf) {
      const lines = [fileHeading(cf ?? pf!)];
      variants.forEach((v, i) => {
        lines.push('', v.label, ...renderHunk(v.hunk, v.w));
        if (v.label !== 'Hunk (superseded)') addAnchors(anchors, path, v.hunk, `${path}#${i}`);
        for (const t of v.threads) lines.push('', 'Discussion' + statusTag(t.status), ...renderComments(t, true));
      });
      blocks.push(lines.join('\n'));
    }
  }
  // 锚点丢了的 (rebase, force push, 或评在别的 commit 上): 文件级 Past discussion, 贴 raw diff, 不转行号
  for (const t of threads.filter((x) => !placed.has(x))) {
    blocks.push([
      `Past discussion on "${t.path}"${statusTag(t.status)}`,
      '(old hunk, baseline lost track)',
      t.diffHunk, '', ...renderComments(t, false),
    ].join('\n'));
  }
  return { text: blocks.join('\n\n'), anchors, threads: byId };
}

// ---------- 4. 结束状态: 模型只填这张表 ----------
export type NewComment = { path: string; startLine?: number; line: number; body: string; suggestion?: string };
export type Outcome = {
  comments: NewComment[];                       // 新的行内评注
  replies: { commentId: number; body: string }[]; // 按讨论串首条评论 id 回复
  resolve: number[];                            // 要 mark resolved 的讨论串
  reopen: number[];                             // 要重新打开的讨论串
  verdict: 'APPROVE' | 'COMMENT' | 'REQUEST_CHANGES';
  summary: string;                              // review 的总评
};

export function validateOutcome(o: Outcome, page: { anchors: Anchors; threads: Map<number, Thread> }): string[] {
  const err: string[] = [];
  for (const c of o.comments) {
    const m = page.anchors.get(c.path);
    const start = c.startLine ?? c.line;
    if (!m) { err.push(`${c.path}: 不在本页可评注的文件里`); continue; }
    if (start > c.line) err.push(`${c.path}:${start}-${c.line}: 起始行大于结束行`);
    const keys = new Set<string | undefined>();
    for (let n = start; n <= c.line; n++) {
      if (!m.has(n)) { err.push(`${c.path}:${n}: 页面上没有这个行号`); break; }
      keys.add(m.get(n));
    }
    if (keys.size > 1) err.push(`${c.path}:${start}-${c.line}: 跨了 hunk`);
  }
  const seen = (id: number, what: string) => (page.threads.has(id) ? true : (err.push(`${what} ${id}: 页面上没有这个讨论串`), false));
  for (const r of o.replies) seen(r.commentId, 'reply');
  for (const id of o.resolve) if (seen(id, 'resolve') && page.threads.get(id)!.status === 'resolved') err.push(`resolve ${id}: 已经是 resolved`);
  for (const id of o.reopen) if (seen(id, 'reopen') && page.threads.get(id)!.status !== 'resolved') err.push(`reopen ${id}: 没有 resolved, 不用重开`);
  for (const id of o.resolve) if (o.reopen.includes(id)) err.push(`${id}: 同时在 resolve 和 reopen 里`);
  return err;
}

// ---------- 5. 服务代码: 一个 pending review 发出全部评注和回复 ----------
export function toMutations(o: Outcome, ctx: { pullRequestId: string; headSha: string; threads: Map<number, Thread> }) {
  const body = (c: NewComment) => (c.suggestion === undefined ? c.body : `${c.body}\n\n\`\`\`suggestion\n${c.suggestion}\n\`\`\``);
  const node = (id: number) => ctx.threads.get(id)!.threadId;
  return [
    { mutation: 'addPullRequestReview', input: { pullRequestId: ctx.pullRequestId, commitOID: ctx.headSha,
      threads: o.comments.map((c) => ({ path: c.path, line: c.line, side: 'RIGHT',
        ...(c.startLine !== undefined && c.startLine !== c.line ? { startLine: c.startLine, startSide: 'RIGHT' } : {}), body: body(c) })) } },
    ...o.replies.map((r) => ({ mutation: 'addPullRequestReviewThreadReply', input: { pullRequestReviewId: '$reviewId', pullRequestReviewThreadId: node(r.commentId), body: r.body } })),
    { mutation: 'submitPullRequestReview', input: { pullRequestReviewId: '$reviewId', event: o.verdict, body: o.summary } },
    ...o.resolve.map((id) => ({ mutation: 'resolveReviewThread', input: { threadId: node(id) } })),
    ...o.reopen.map((id) => ({ mutation: 'unresolveReviewThread', input: { threadId: node(id) } })),
  ];
}

// ---------- 自测: 幻灯片上的两个例子 ----------
// 代码行, 作者, 正文和 4379220937, 3364360599 两个评论 id 取自幻灯片; 其余 id, commit 和 libcxx 的行号是自测用的假值
function selfTest() {
  const assert = (ok: boolean, msg: string) => { if (!ok) throw new Error(msg); };
  const multibyte = [
    'diff --git a/common/multibyte.h b/common/multibyte.h',
    'index 4967818..ce4f153 100644',
    '--- a/common/multibyte.h',
    '+++ b/common/multibyte.h',
    '@@ -114,6 +114,12 @@ typedef    char            RCHAR_T;',
    '  * Locale insensitive character category detection.',
    '  */',
    ' ',
    '+static __inline int',
    '+issptab(CHAR_T ch)',
    '+{',
    "+       return ch == ' ' || ch == '\\t';",
    '+}',
    '+',
    ' static __inline int',
    ' isatoz(CHAR_T c)',
    ' {',
  ].join('\n');
  const r1 = renderFirstRound(parseUnified(multibyte));
  console.log('=== 第一轮页面 ===\n' + r1.text);
  const page1 = { anchors: r1.anchors, threads: new Map<number, Thread>() };
  const ok: Outcome = { comments: [{ path: 'common/multibyte.h', startLine: 119, line: 121, body: 'vertical tab 也算空白?', suggestion: "{\n       return ch == ' ' || ch == '\\t' || ch == '\\v';\n}" }], replies: [], resolve: [], reopen: [], verdict: 'COMMENT', summary: '一处建议' };
  const bad: Outcome = { ...ok, comments: [{ path: 'common/multibyte.h', startLine: 120, line: 126, body: 'x' }] };
  console.log('=== 校验 ===\nok: ' + JSON.stringify(validateOutcome(ok, page1)) + '\nbad: ' + JSON.stringify(validateOutcome(bad, page1)));
  assert(r1.text.includes("120 +       return ch == ' '"), 'return 行应是 120');
  assert(validateOutcome(ok, page1).length === 0 && validateOutcome(bad, page1).length === 1, '校验结果不对');

  const ctxTop = ['@@ -801,6 +801,11 @@ struct Ctx : CommonLinkerContext {',
    '   // Pointer to the output of the embedded unoptimized dynamic debugging',
    '   // relocatable link.',
    '   std::unique_ptr<llvm::FileOutputBuffer> dynDbgOutput;'];
  const ctxTail = ['+  // Mutex pool used by ObjFile::maybeCreateDynDbgGCInfo(). Use a pool of',
    '+  // mutexes rather than one per object file.',
    '+  std::vector<std::mutex> dynDbgGCMutexPool;',
    ' };', ' ', ' // The first two elements of versionDefinitions represent VER_NDX_LOCAL'];
  const head = ['diff --git a/lld/ELF/Config.h b/lld/ELF/Config.h', '--- a/lld/ELF/Config.h', '+++ b/lld/ELF/Config.h'];
  const prev = parseUnified([...head, ...ctxTop,
    '+  // GC roots for the dynamic debugging relocatable link.',
    '+  SmallVector<llvm::StringRef, 0> dynDbgGCRoots;', ...ctxTail].join('\n'));
  const cur = parseUnified([...head, ...ctxTop,
    '+  // The "inner" GC roots for the dynamic debugging relocatable link.',
    '+  SmallVector<llvm::StringRef, 0> dynDbgInnerGCRoots;', ...ctxTail].join('\n'));
  const threads: Thread[] = [
    { threadId: 'PRRT_a', path: 'lld/ELF/Config.h', commit: 'c1', line: 805, status: 'open', diffHunk: '', comments: [
      { commentId: 4379220937, author: 'smithp35', body: 'could we call this `innerDynDbgGCRoots` it would then be obvious at the call\nsite that these were for the inner object.' },
      { commentId: 4379220999, author: 'nga888', body: "I'll probably go with `dynDbgInnerGCRoots`." }] },
    { threadId: 'PRRT_b', path: 'libcxx/modules/std/utility.inc', commit: 'c0', line: 94, status: 'resolved',
      diffHunk: '@@ -89,6 +89,11 @@ export namespace std {\n   using std::in_place_index;\n   using std::in_place_index_t;\n \n+#if _LIBCPP_STD_VER >= 26\n+  using std::constant_wrapper;',
      comments: [{ commentId: 3364360599, author: 'ldionne', body: "Shouldn't that have been added in the `constant_wrapper` patch? If\nso, let's add it in a separate PR that is a small fix to the\n`constant_wrapper` PR already landed." },
        { commentId: 3364360600, author: 'huixie90', body: 'https://github.com/llvm/llvm-project/pull/202038' }] },
  ];
  const r2 = renderReReview(prev, cur, threads, 'c1', 'c2');
  console.log('=== 第二轮页面 ===\n' + r2.text);
  assert(r2.text.indexOf('Hunk (superseded)') < r2.text.indexOf('Discussion') && r2.text.indexOf('Discussion') < r2.text.indexOf('Hunk (new)'), '讨论串应夹在新旧 hunk 中间');
  const o2: Outcome = { comments: [], replies: [{ commentId: 4379220937, body: '改名已落地, 这条可以关了.' }], resolve: [4379220937], reopen: [], verdict: 'APPROVE', summary: '上轮的问题都已处理.' };
  const bad2: Outcome = { ...o2, comments: [{ path: 'lld/ELF/Config.h', line: 812, body: 'x' }], resolve: [3364360599] };
  console.log('=== 第二轮校验 ===\nok: ' + JSON.stringify(validateOutcome(o2, r2)) + '\nbad: ' + JSON.stringify(validateOutcome(bad2, r2)));
  assert(validateOutcome(o2, r2).length === 0 && validateOutcome(bad2, r2).length === 2, '第二轮校验结果不对');
  console.log('=== 发布计划 ===\n' + JSON.stringify(toMutations(o2, { pullRequestId: 'PR_kw', headSha: 'c2', threads: r2.threads }), null, 1));
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) selfTest();
