"""运行配置：全部走环境变量，切换真/假件不改业务代码（§8.5）。"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent          # software/


@dataclass
class Config:
    cam: str = "synth:scenarios/s1_single_static.json"
    cloud: str = "fake"
    mcu: str = "fake"
    eos_short_ms: int = 300
    look_ahead_ms: int = 100
    seed: int = 7
    jitter: bool = True
    fault: str | None = None
    malformed: str | None = None
    out_dir: Path = field(default_factory=lambda: ROOT / "out")
    probe_gap_ms: int = 2000

    @classmethod
    def from_env(cls) -> "Config":
        c = cls()
        c.cam = os.getenv("WALLE_CAM", c.cam)
        c.cloud = os.getenv("WALLE_CLOUD", c.cloud)
        c.mcu = os.getenv("WALLE_MCU", c.mcu)
        c.eos_short_ms = int(os.getenv("WALLE_EOS_SHORT_MS", c.eos_short_ms))
        c.look_ahead_ms = int(os.getenv("WALLE_LOOK_AHEAD_MS", c.look_ahead_ms))
        c.seed = int(os.getenv("WALLE_SEED", c.seed))
        c.jitter = os.getenv("WALLE_JITTER", "1") not in ("0", "false", "False")
        c.fault = os.getenv("WALLE_FAULT") or None
        c.malformed = os.getenv("WALLE_MALFORMED") or None
        c.out_dir = Path(os.getenv("WALLE_OUT", str(c.out_dir)))
        return c

    def cam_path(self) -> Path:
        spec = self.cam.split(":", 1)
        if len(spec) == 2 and spec[0] == "synth":
            p = Path(spec[1])
            return p if p.is_absolute() else ROOT / p
        return ROOT / "scenarios" / "s1_single_static.json"
