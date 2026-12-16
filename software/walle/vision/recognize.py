"""认人与属性（perception-design.md §6.5、§6.6）。

v0.1 用 **合成 embedding**：由身份标签派生单位向量 + 噪声，用于验证
"阈值 + margin 判定"这条逻辑本身。真实 MobileFaceNet 接入点是 `MobileFaceNetEmbedder`。
**合成数据不能用于准确率验收**——那是 M3b 用真实底库做的事。
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from ..contracts import FaceAttrs

DIM = 64
CLOTH_COLORS = ("米黄", "白", "黑", "灰", "蓝", "红", "绿", "其他")


def _unit(vec: list[float]) -> list[float]:
    n = math.sqrt(sum(v * v for v in vec)) or 1.0
    return [v / n for v in vec]


def _seed_vector(key: str, dim: int = DIM) -> list[float]:
    rng = random.Random(f"walle-emb:{key}")
    return _unit([rng.gauss(0, 1) for _ in range(dim)])


def cosine(a: list[float], b: list[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


class SynthEmbedder:
    def __init__(self, *, noise: float = 0.30, seed: int = 11, dim: int = DIM) -> None:
        self.noise = noise
        self.rng = random.Random(seed)
        self.dim = dim

    def embed(self, person: str | None, *, tid: int = 0) -> list[float]:
        key = person if person else f"stranger:{tid}"
        base = _seed_vector(key, self.dim)
        jitter = [self.rng.gauss(0, self.noise / math.sqrt(self.dim)) for _ in range(self.dim)]
        return _unit([b + j for b, j in zip(base, jitter)])


class MobileFaceNetEmbedder:  # pragma: no cover - M3b
    def __init__(self, model_path: str | None = None) -> None:
        self.model_path = model_path

    def embed(self, person, *, tid: int = 0):
        try:
            import ncnn  # noqa: F401
        except Exception as exc:
            raise RuntimeError("认人需要 ncnn + mobilefacenet.int8（架构 §2.1）。"
                               "无硬件阶段用 SynthEmbedder。") from exc
        raise RuntimeError("MobileFaceNetEmbedder 在 v0.1 未接线（M3b 实现）")


@dataclass(frozen=True)
class Identity:
    name: str | None
    sim: float
    status: str          # known | stranger | unknown


class Recognizer:
    """余弦相似度 + 阈值 + margin。margin 是压"陌生人误认"最有效的一招。"""

    def __init__(self, embedder=None, *, threshold: float = 0.42, margin: float = 0.05) -> None:
        self.embedder = embedder or SynthEmbedder()
        self.threshold = threshold
        self.margin = margin
        self.gallery: dict[str, list[list[float]]] = {}

    # -- 注册 ---------------------------------------------------------------
    def register(self, name: str, person_key: str | None = None, *, samples: int = 3) -> int:
        key = person_key or name
        embs = [self.embedder.embed(key, tid=i) for i in range(samples)]
        self.gallery[name] = embs
        return len(embs)

    def clear(self) -> None:
        self.gallery.clear()

    # -- 判定 ---------------------------------------------------------------
    def identify(self, person: str | None, *, tid: int = 0) -> Identity:
        emb = self.embedder.embed(person, tid=tid)
        return self.identify_embedding(emb)

    def identify_embedding(self, emb: list[float]) -> Identity:
        if not self.gallery:
            return Identity(None, 0.0, "unknown")
        scored = []
        for name, embs in self.gallery.items():
            scored.append((name, max(cosine(emb, e) for e in embs)))
        scored.sort(key=lambda x: x[1], reverse=True)
        top1, s1 = scored[0]
        s2 = scored[1][1] if len(scored) > 1 else -1.0
        if s1 >= self.threshold and (s1 - s2) >= self.margin:
            return Identity(top1, round(s1, 3), "known")
        return Identity(None, round(s1, 3), "stranger")


def attributes(glasses: bool | None, cloth: str | None) -> FaceAttrs:
    c = cloth if cloth in CLOTH_COLORS else (cloth if cloth else None)
    return FaceAttrs(glasses=glasses, cloth=c)


def quality_gate(w: float, *, min_w: float = 0.10) -> bool:
    """注册质量门：框太小的帧不进底库（§6.5）。"""
    return w >= min_w
