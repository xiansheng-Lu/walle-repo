"""音频时间轴：动作与声音共用的时基（perception-design.md §5.4）。

关键：动作的绝对时刻 = t_audio0 + t_start，其中 t_audio0 是**首个样本被 I2S 消费**的
硬件时刻；MCU 侧用"已播放样本数 / 采样率"推进，所以音频欠载时动作自动跟着停，
不会出现"先动手后出声"。
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .contracts import BLOCK_MS, SAMPLE_RATE


@dataclass
class AudioTimeline:
    sample_rate: int = SAMPLE_RATE
    sentence_samples: list[int] = field(default_factory=list)
    total_samples: int = 0

    def add_sentence(self, pcm_bytes: int) -> int:
        n = pcm_bytes // 2                      # 16bit mono
        self.sentence_samples.append(n)
        self.total_samples += n
        return n

    # -- 换算 ---------------------------------------------------------------
    def samples_to_us(self, n: int) -> int:
        return int(n / self.sample_rate * 1_000_000)

    def samples_to_ms(self, n: int) -> float:
        return n / self.sample_rate * 1000.0

    def ms(self) -> float:
        return self.samples_to_ms(self.total_samples)

    def accent_ms(self) -> list[int]:
        """每句开头 +40ms 的 accent 时刻（ms，相对 t_audio0）。"""
        out, offset = [], 0
        for n in self.sentence_samples:
            out.append(int(self.samples_to_ms(offset)) + 40)
            offset += n
        return out


@dataclass
class SampleClock:
    """MCU 侧：以"已消费样本"为时间原点，而不是墙钟。"""

    t_audio0_us: int | None = None
    played_samples: int = 0
    sample_rate: int = SAMPLE_RATE

    def start(self, now_us: int) -> None:
        if self.t_audio0_us is None:
            self.t_audio0_us = now_us

    def consume(self, samples: int) -> None:
        self.played_samples += samples

    @property
    def elapsed_ms(self) -> float:
        return self.played_samples / self.sample_rate * 1000.0

    def now_ms(self) -> float | None:
        """动作时基上的"当前时刻"（ms）；音频未开始时为 None。"""
        return None if self.t_audio0_us is None else self.elapsed_ms


def same_beat_offset_ms(motion_start_us: int, audio_play_us: int) -> float:
    """同拍偏差：动作首段起手 与 音频首样本 的差（ms）。目标 P95 ≤40ms。"""
    return abs(motion_start_us - audio_play_us) / 1000.0


def block_samples() -> int:
    return int(SAMPLE_RATE * BLOCK_MS / 1000)
