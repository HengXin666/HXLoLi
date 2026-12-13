/**
 * 把 data/friendLinks.ts 当数据解析, 不执行任何代码
 *
 * 只认 `export const friendLinks: FriendLink[] = [ ... ];` 这个数组:
 * 数组里只允许对象字面量, 对象的键只允许 FriendLink 的字段, 值只允许字符串字面量, 可以有注释和尾逗号
 * 数组以外的部分原样返回 (prefix / suffix), 由调用方和主分支比对
 */

const START = /export\s+const\s+friendLinks\s*:\s*FriendLink\[\]\s*=\s*\[/;
const FIELDS = new Set(['name', 'owner', 'url', 'github', 'avatar', 'description']);
const ESCAPES = { n: '\n', t: '\t', r: '\r', '\\': '\\', "'": "'", '"': '"', '/': '/' };

export function parseFriendLinksSource(source) {
  const m = START.exec(source);
  if (!m) throw new Error('未找到 `export const friendLinks: FriendLink[] = [`');
  const prefixEnd = m.index + m[0].length;
  let i = prefixEnd;

  const at = () => `第 ${source.slice(0, i).split('\n').length} 行`;
  const expect = (ch) => {
    if (source[i] !== ch)
      throw new Error(`${at()}: 期望 "${ch}", 实际是 "${source[i] ?? '文件结尾'}"`);
    i++;
  };

  // 跳过空白和注释
  const skip = () => {
    for (;;) {
      while (i < source.length && /\s/.test(source[i])) i++;
      if (source.startsWith('//', i)) {
        const end = source.indexOf('\n', i);
        i = end === -1 ? source.length : end;
      } else if (source.startsWith('/*', i)) {
        const end = source.indexOf('*/', i + 2);
        if (end === -1) throw new Error(`${at()}: 注释没有结束`);
        i = end + 2;
      } else {
        return;
      }
    }
  };

  // 单引号或双引号字符串, 只允许简单转义和 \uXXXX
  const readString = () => {
    const quote = source[i];
    if (quote !== '"' && quote !== "'") throw new Error(`${at()}: 值只允许字符串字面量`);
    i++;
    let out = '';
    for (;;) {
      const ch = source[i];
      if (ch === undefined || ch === '\n') throw new Error(`${at()}: 字符串没有结束`);
      i++;
      if (ch === quote) return out;
      if (ch !== '\\') {
        out += ch;
        continue;
      }
      const esc = source[i++];
      if (esc in ESCAPES) {
        out += ESCAPES[esc];
      } else if (esc === 'u' && /^[0-9a-fA-F]{4}$/.test(source.slice(i, i + 4))) {
        out += String.fromCharCode(parseInt(source.slice(i, i + 4), 16));
        i += 4;
      } else {
        throw new Error(`${at()}: 不支持的转义 "\\${esc ?? ''}"`);
      }
    }
  };

  const readKey = () => {
    let key;
    if (source[i] === '"' || source[i] === "'") {
      key = readString();
    } else {
      key = /^[A-Za-z_$][\w$]*/.exec(source.slice(i))?.[0];
      if (!key) throw new Error(`${at()}: 期望字段名`);
      i += key.length;
    }
    if (!FIELDS.has(key)) throw new Error(`${at()}: 不允许的字段 "${key}"`);
    return key;
  };

  const readObject = () => {
    expect('{');
    const obj = {};
    for (;;) {
      skip();
      if (source[i] === '}') break;
      const key = readKey();
      if (Object.hasOwn(obj, key)) throw new Error(`${at()}: 字段 "${key}" 重复`);
      skip();
      expect(':');
      skip();
      obj[key] = readString();
      skip();
      if (source[i] === ',') i++;
      else if (source[i] !== '}') throw new Error(`${at()}: 字段之间缺少 ","`);
    }
    i++;
    return obj;
  };

  const links = [];
  for (;;) {
    skip();
    if (source[i] === ']') break;
    links.push(readObject());
    skip();
    if (source[i] === ',') i++;
    else if (source[i] !== ']') throw new Error(`${at()}: 条目之间缺少 ","`);
  }
  i++;

  return { links, prefix: source.slice(0, prefixEnd), suffix: source.slice(i) };
}
