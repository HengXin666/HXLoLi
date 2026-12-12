// 音乐资源的内存记忆: 歌词文本, 字体等

/** 按键记住异步取到的资源: 同一键并发只取一次, 取到后留在内存, 失败即忘; 超出上限按最近使用淘汰 */
export class ResourceMemo<T> {
  private readonly entries = new Map<string, { promise: Promise<T>; bytes: number }>();
  private bytes = 0;

  constructor(
    private readonly maxEntries: number,
    private readonly maxBytes = Infinity,
    private readonly sizeOf: (value: T) => number = () => 0,
  ) {}

  /**
   * 取键对应的资源; 没记住时调用 load, 并发的同键调用共用这一次
   * .agents/notes/implemented/feature/2026-12-12-music-lyrics-fetch-once.md
   */
  get(key: string, load: () => Promise<T>): Promise<T> {
    const hit = this.entries.get(key);
    if (hit) {
      // Map 按插入顺序迭代, 删了重插就成了最近使用
      this.entries.delete(key);
      this.entries.set(key, hit);
      return hit.promise;
    }
    const entry = { promise: load(), bytes: 0 };
    this.entries.set(key, entry);
    entry.promise.then(
      (value) => {
        if (this.entries.get(key) !== entry) return;
        entry.bytes = this.sizeOf(value);
        this.bytes += entry.bytes;
        this.evict();
      },
      () => { this.forget(key, entry); },
    );
    this.evict();
    return entry.promise;
  }

  private forget(key: string, entry: { bytes: number }): void {
    if (this.entries.get(key) !== entry) return;
    this.entries.delete(key);
    this.bytes -= entry.bytes;
  }

  private evict(): void {
    for (const [key, entry] of this.entries) {
      if (this.entries.size <= this.maxEntries && this.bytes <= this.maxBytes) return;
      // 只剩最新的一条时不再淘汰, 哪怕它自己就超过字节上限
      if (this.entries.size === 1) return;
      this.forget(key, entry);
    }
  }
}
