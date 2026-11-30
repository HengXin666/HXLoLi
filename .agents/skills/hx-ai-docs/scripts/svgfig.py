"""结构图生成: 节点, 连线, 色带, 输出套用 kb-note.css 类名的 SVG."""

import math


def esc(s):
    return (
        s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def cls_attr(*names):
    c = " ".join(n for n in names if n)
    return f' class="{c}"' if c else ""


class Fig:
    def __init__(self, w, h, label):
        self.w, self.h, self.label = w, h, label
        self.bg, self.edges, self.nodes, self.labels = [], [], [], []

    def zone(self, x, y, w, h):
        self.bg.append(
            f'<rect rx="12" ry="12" x="{x}" y="{y}" width="{w}" height="{h}" class="box zone"/>'
        )

    def band(self, x, y, w, h, cls=""):
        self.bg.append(
            f'<rect rx="6" ry="6" x="{x}" y="{y}" width="{w}" height="{h}"{cls_attr("band", cls)}/>'
        )

    def ghost(self, x, y, w, h):
        self.bg.append(
            f'<rect rx="6" ry="6" x="{x}" y="{y}" width="{w}" height="{h}" class="box ghost"/>'
        )

    def box(self, x, y, w, h, text, cls="", text_cls=""):
        r = h / 2 if "pill" in cls.split() and h <= 44 else 8
        self.nodes.append(
            f'<g class="nd"><rect rx="{r}" ry="{r}" x="{x}" y="{y}" width="{w}" height="{h}"{cls_attr("box", cls)}/>'
            f'<text x="{x + w / 2}" y="{y + h / 2 + 5}" text-anchor="middle"{cls_attr(text_cls)}>{esc(text)}</text></g>'
        )

    def text(self, x, y, text, cls="", anchor="start"):
        self.labels.append(
            f'<text x="{x}" y="{y}"{cls_attr(cls)} text-anchor="{anchor}">{esc(text)}</text>'
        )

    def code(self, x, y, src, cell=14):
        xs = " ".join(str(x + i * cell + cell / 2) for i in range(len(src)))
        # 每个字符一个 x, 空格不能被 SVG 合并, 否则后面的字全部错位
        self.labels.append(
            f'<text x="{xs}" y="{y}" text-anchor="middle" xml:space="preserve">{esc(src)}</text>'
        )

    def line(self, pts, cls="", head=True, both=False):
        pts = [tuple(p) for p in pts]
        assert len(pts) >= 2, "line() needs at least two points"
        assert pts[-1] != pts[-2] and pts[0] != pts[1], (
            "line() end segment has zero length"
        )
        tone = "pk" if "pk" in cls.split() else "gd" if "gd" in cls.split() else ""
        heads = []
        # 线身停在箭头底边, 线帽不会戳出箭尖
        if head:
            heads.append(self._head(pts[-1], pts[-2], tone))
            pts[-1] = self._base(pts[-1], pts[-2])
        if both:
            heads.append(self._head(pts[0], pts[1], tone))
            pts[0] = self._base(pts[0], pts[1])
        d = "M" + " L".join(f"{x:g} {y:g}" for x, y in pts)
        self.edges += [f'<path d="{d}"{cls_attr("ln", cls)}/>', *heads]

    @staticmethod
    def _base(tip, prev, size=7):
        dx, dy = tip[0] - prev[0], tip[1] - prev[1]
        n = math.hypot(dx, dy)
        return (round(tip[0] - dx / n * size, 1), round(tip[1] - dy / n * size, 1))

    def _head(self, tip, prev, tone):
        dx, dy = tip[0] - prev[0], tip[1] - prev[1]
        n = math.hypot(dx, dy)
        ux, uy = dx / n, dy / n
        bx, by = self._base(tip, prev)
        px, py = -uy * 3.2, ux * 3.2
        d = f"M{tip[0]:.1f} {tip[1]:.1f} L{bx + px:.1f} {by + py:.1f} L{bx - px:.1f} {by - py:.1f}Z"
        return f'<path d="{d}"{cls_attr("ah", tone)}/>'

    def save(self, path):
        body = "".join(
            [
                f'<g class="bg">{"".join(self.bg)}</g>',
                f'<g class="edges">{"".join(self.edges)}</g>',
                f'<g class="nodes">{"".join(self.nodes)}</g>',
                f'<g class="labels">{"".join(self.labels)}</g>',
            ]
        )
        svg = (
            f'<svg xmlns="http://www.w3.org/2000/svg" role="img" aria-label="{esc(self.label)}" '
            f'viewBox="0 0 {self.w} {self.h}">{body}</svg>'
        )
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(svg)
