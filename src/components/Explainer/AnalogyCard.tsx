import React, { type ReactNode } from 'react';
import './tokens.css';

export interface AnalogyCardProps {
    /** 新概念, 也就是系统里的部件名 (等宽显示) */
    part: ReactNode;
    /** 它像什么: 读者熟悉的东西 */
    like: ReactNode;
    /** 一样的地方 */
    same: ReactNode;
    /** 不一样的地方: 类比会让人想错的那一处 */
    diff: ReactNode;
    /** 读屏用的标签, 默认 "它像什么" (不显示, 约等号已经说了) */
    caption?: ReactNode;
}

/**
 * 类比卡: 新概念 ≈ 熟悉事物, 下面两栏 "一样" 和 "不一样" (小号灰字, 不加图标和颜色).
 * 只收文字, 没有插图位: 类比靠一样 / 不一样两栏讲清, 插画不回答问题 (见 CATALOG.md 的 "图的删除测试")
 */
export function AnalogyCard({ part, like, same, diff, caption = '它像什么' }: AnalogyCardProps): ReactNode {
    return (
        <div className="hxe hxe-card hxe-analogy">
            <div className="head">
                <div className="eqline">
                    <span className="cap">{caption}</span>
                    <span className="part">{part}</span>
                    <span className="approx" aria-label="约等于">≈</span>
                    <span className="like">{like}</span>
                </div>
            </div>
            <div className="cols">
                <div className="acol same">
                    <div className="k">一样</div>
                    <div>{same}</div>
                </div>
                <div className="acol diff">
                    <div className="k">不一样</div>
                    <div>{diff}</div>
                </div>
            </div>
        </div>
    );
}
