import React, { useState, type ReactNode } from 'react';
import './tokens.css';
import './widgets.css';
import { Srcs } from './Prose';

export interface Layer {
    /** 短编号, 比如 L2a */
    id: string;
    name: ReactNode;
    /** 按钮上的一行说明 */
    short?: ReactNode;
    /** 详情卡里的字段, 按顺序 */
    fields: { k: ReactNode; v: ReactNode }[];
    src?: string[];
}

export interface LayerPickerProps {
    title?: ReactNode;
    /** 从上到下的顺序 */
    layers: Layer[];
    /** 初始选中的 id */
    initial?: string;
    caption?: ReactNode;
    /** 每层 src 的仓库根, 见 Src */
    repo?: string;
}

/** 分层选择: 左边一叠层, 点一层右边看它能放什么, 谁执行 */
export function LayerPicker({ title, layers, initial, caption, repo }: LayerPickerProps): ReactNode {
    const [sel, setSel] = useState(initial ?? layers[0]?.id);
    const cur = layers.find((l) => l.id === sel) ?? layers[0];
    return (
        <div className="hxe hxe-card hxe-layers">
            {title ? <div className="ltitle">{title}</div> : null}
            <div className="lgrid">
                <div className="stack" role="tablist" aria-orientation="vertical">
                    {layers.map((l) => (
                        <button
                            key={l.id}
                            type="button"
                            role="tab"
                            aria-selected={l.id === cur.id}
                            className={`lbtn${l.id === cur.id ? ' on' : ''}`}
                            onClick={() => setSel(l.id)}
                        >
                            <span className="lid">{l.id}</span>
                            <span><span className="lname">{l.name}</span>{l.short ? <span className="lshort">{l.short}</span> : null}</span>
                        </button>
                    ))}
                </div>
                <div className="detail" role="tabpanel" key={cur.id}>
                    <h5>{cur.name}</h5>
                    <dl>
                        {cur.fields.map((f, i) => (
                            <React.Fragment key={i}><dt>{f.k}</dt><dd>{f.v}</dd></React.Fragment>
                        ))}
                    </dl>
                    {cur.src ? <div style={{ marginTop: 10 }}><Srcs list={cur.src} repo={repo} /></div> : null}
                </div>
            </div>
            {caption ? <div className="lcap">{caption}</div> : null}
        </div>
    );
}
