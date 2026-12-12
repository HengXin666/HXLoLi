import React, { type ReactNode } from 'react';
import './tokens.css';
import './widgets.css';

/** 一条聊天. kind: sys 系统提示, me 自己, u 别人, bot 机器人 */
export interface ChatItem {
    kind: 'sys' | 'me' | 'u' | 'bot';
    who?: string;
    text: string;
}

/** 一行终端. cmd 命令 (前面画 $), out 输出, ok 成功, em 提示 */
export interface TermLine {
    kind: 'cmd' | 'out' | 'ok' | 'em';
    text: string;
}

export interface ChatTermStep {
    /** 顶部状态条 */
    status: string;
    chat?: ChatItem[];
    term?: TermLine[];
    /** 聊天窗右上角的在线提示 */
    presence?: string;
    /** 从这一步起清空, 演示另一段 */
    reset?: boolean;
}

export interface ChatTermProps {
    steps: ChatTermStep[];
    /** 由 Stepper 注入 */
    step?: number;
    chatTitle?: string;
    termTitle?: string;
}

function withAt(text: string): ReactNode {
    return text.split(/(@\S+)/).map((p, i) => (p.startsWith('@') ? <span key={i} className="at">{p}</span> : p));
}

/** 左边群聊, 右边 Agent 所在机器的终端. 内容从最近一个 reset 步累积到当前步 */
export function ChatTerm({ steps, step, chatTitle = '# 群聊', termTitle = 'Agent 所在机器' }: ChatTermProps): ReactNode {
    const cur = Math.min(step ?? steps.length - 1, steps.length - 1);
    let from = 0;
    for (let k = cur; k >= 0; k--) {
        if (steps[k].reset) { from = k; break; }
    }
    const chat: ChatItem[] = [];
    const term: TermLine[] = [];
    for (let k = from; k <= cur; k++) {
        chat.push(...(steps[k].chat ?? []));
        term.push(...(steps[k].term ?? []));
    }
    const s = steps[cur];
    return (
        <div className="hxe-chatterm">
            <div className="status">{s.status}</div>
            <div className="duo">
                <div className="pane">
                    <div className="phd"><span>{chatTitle}</span><span className="pres">{s.presence ?? ''}</span></div>
                    <div className="chat">
                        {chat.length === 0 ? <span className="empty">群里还没有消息</span> : chat.map((c, i) => (
                            <div key={`${from}-${i}`} className={`bub ${c.kind}`}>
                                {c.kind !== 'sys' && c.who ? <span className="who">{c.who}{c.kind === 'bot' ? ' · Agent' : ''}</span> : null}
                                {withAt(c.text)}
                            </div>
                        ))}
                    </div>
                </div>
                <div className="pane dark">
                    <div className="phd"><span>{termTitle}</span><span>bash</span></div>
                    <div className="term">
                        {term.length === 0 ? <span className="empty">还没有命令</span> : term.map((t, i) => (
                            <div key={`${from}-${i}`} className={`ln ${t.kind}`}>{t.text}</div>
                        ))}
                    </div>
                </div>
            </div>
        </div>
    );
}
