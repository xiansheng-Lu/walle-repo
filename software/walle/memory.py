"""记忆：5 人 + 最近 8 轮，本地 sqlite（perception-design.md §4.6）。

隐私：只存名字/备注/特征向量的**占位**；"删除我的数据" = 删表 + VACUUM + 回读为空。
"""

from __future__ import annotations

import re
import sqlite3
from dataclasses import dataclass

MAX_PEOPLE = 5
MAX_TURNS = 8
PII_KEYS = ("身份证", "电话", "住址", "银行卡")


@dataclass
class Person:
    name: str
    note: str
    last_seen: float


class Memory:
    def __init__(self, path: str = ":memory:") -> None:
        self.db = sqlite3.connect(path)
        self.db.execute("CREATE TABLE IF NOT EXISTS person("
                        "name TEXT PRIMARY KEY, note TEXT, last_seen REAL)")
        self.db.execute("CREATE TABLE IF NOT EXISTS turn("
                        "id INTEGER PRIMARY KEY AUTOINCREMENT, role TEXT, text TEXT, ts REAL)")
        self.db.commit()

    # -- 写 -----------------------------------------------------------------
    def write(self, payload: dict, *, ts: float = 0.0) -> bool:
        name = str(payload.get("name") or "").strip()[:8]
        note = str(payload.get("note") or "").strip()[:20]
        if not name:
            return False
        if any(k in name + note for k in PII_KEYS) or re.search(r"\d{11,}", name + note):
            return False
        self.db.execute(
            "INSERT INTO person(name, note, last_seen) VALUES(?,?,?) "
            "ON CONFLICT(name) DO UPDATE SET note=excluded.note, last_seen=excluded.last_seen",
            (name, note, ts))
        rows = self.db.execute("SELECT name FROM person ORDER BY last_seen DESC").fetchall()
        for (old,) in rows[MAX_PEOPLE:]:
            self.db.execute("DELETE FROM person WHERE name=?", (old,))
        self.db.commit()
        return True

    def add_turn(self, role: str, text: str, *, ts: float = 0.0) -> None:
        self.db.execute("INSERT INTO turn(role, text, ts) VALUES(?,?,?)", (role, text[:60], ts))
        self.db.execute("DELETE FROM turn WHERE id NOT IN "
                        "(SELECT id FROM turn ORDER BY id DESC LIMIT ?)", (MAX_TURNS,))
        self.db.commit()

    # -- 读 -----------------------------------------------------------------
    def people(self) -> list[Person]:
        return [Person(*r) for r in self.db.execute(
            "SELECT name, note, last_seen FROM person ORDER BY last_seen DESC")]

    def lookup(self, name: str) -> Person | None:
        row = self.db.execute("SELECT name, note, last_seen FROM person WHERE name=?",
                              (name,)).fetchone()
        return Person(*row) if row else None

    def prompt(self) -> str:
        ps = self.people()
        if not ps:
            return ""
        return "；".join(f"{p.name}（{p.note}）" if p.note else p.name for p in ps)[:60]

    # -- 删除 ---------------------------------------------------------------
    def delete_all(self) -> bool:
        self.db.execute("DROP TABLE IF EXISTS person")
        self.db.execute("DROP TABLE IF EXISTS turn")
        self.db.commit()
        self.db.execute("VACUUM")
        self.db.execute("CREATE TABLE IF NOT EXISTS person("
                        "name TEXT PRIMARY KEY, note TEXT, last_seen REAL)")
        self.db.execute("CREATE TABLE IF NOT EXISTS turn("
                        "id INTEGER PRIMARY KEY AUTOINCREMENT, role TEXT, text TEXT, ts REAL)")
        self.db.commit()
        return self.people() == [] and \
            self.db.execute("SELECT COUNT(*) FROM turn").fetchone()[0] == 0

    # -- 生命周期 -----------------------------------------------------------
    def close(self) -> None:
        try:
            self.db.close()
        except Exception:
            pass

    def __del__(self) -> None:
        self.close()
