"""
Database models and operations using SQLite.
Stores robot configurations, trajectories, and obstacle setups.
"""
import sqlite3
import json
import os
from typing import List, Optional
from contextlib import contextmanager

DB_PATH = os.path.join(os.path.dirname(__file__), "robot.db")


def get_db():
    conn = sqlite3.connect(DB_PATH)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA journal_mode=WAL")
    return conn


@contextmanager
def db_session():
    conn = get_db()
    try:
        yield conn
        conn.commit()
    finally:
        conn.close()


def init_db():
    with db_session() as conn:
        conn.executescript("""
            CREATE TABLE IF NOT EXISTS robot_config (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                dh_params TEXT NOT NULL,
                joint_limits TEXT NOT NULL,
                link_radii TEXT NOT NULL,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );

            CREATE TABLE IF NOT EXISTS trajectory (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                traj_type TEXT NOT NULL,
                data TEXT NOT NULL,
                collision_result TEXT,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );

            CREATE TABLE IF NOT EXISTS obstacle_set (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                obstacles TEXT NOT NULL,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );

            CREATE TABLE IF NOT EXISTS saved_pose (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT NOT NULL,
                joint_angles TEXT NOT NULL,
                ee_pose TEXT,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );
        """)


def save_trajectory(name: str, traj_type: str, data: dict, collision_result: dict = None) -> int:
    with db_session() as conn:
        cursor = conn.execute(
            "INSERT INTO trajectory (name, traj_type, data, collision_result) VALUES (?, ?, ?, ?)",
            (name, traj_type, json.dumps(data), json.dumps(collision_result) if collision_result else None)
        )
        return cursor.lastrowid


def get_trajectories() -> List[dict]:
    with db_session() as conn:
        rows = conn.execute("SELECT id, name, traj_type, created_at FROM trajectory ORDER BY id DESC").fetchall()
        return [dict(r) for r in rows]


def get_trajectory(traj_id: int) -> Optional[dict]:
    with db_session() as conn:
        row = conn.execute("SELECT * FROM trajectory WHERE id = ?", (traj_id,)).fetchone()
        if row:
            result = dict(row)
            result["data"] = json.loads(result["data"])
            if result["collision_result"]:
                result["collision_result"] = json.loads(result["collision_result"])
            return result
        return None


def save_obstacle_set(name: str, obstacles: List[dict]) -> int:
    with db_session() as conn:
        cursor = conn.execute(
            "INSERT INTO obstacle_set (name, obstacles) VALUES (?, ?)",
            (name, json.dumps(obstacles))
        )
        return cursor.lastrowid


def get_obstacle_sets() -> List[dict]:
    with db_session() as conn:
        rows = conn.execute("SELECT * FROM obstacle_set ORDER BY id DESC").fetchall()
        result = []
        for r in rows:
            d = dict(r)
            d["obstacles"] = json.loads(d["obstacles"])
            result.append(d)
        return result


def save_pose(name: str, joint_angles: List[float], ee_pose: dict = None) -> int:
    with db_session() as conn:
        cursor = conn.execute(
            "INSERT INTO saved_pose (name, joint_angles, ee_pose) VALUES (?, ?, ?)",
            (name, json.dumps(joint_angles), json.dumps(ee_pose) if ee_pose else None)
        )
        return cursor.lastrowid


def get_saved_poses() -> List[dict]:
    with db_session() as conn:
        rows = conn.execute("SELECT * FROM saved_pose ORDER BY id DESC").fetchall()
        result = []
        for r in rows:
            d = dict(r)
            d["joint_angles"] = json.loads(d["joint_angles"])
            if d["ee_pose"]:
                d["ee_pose"] = json.loads(d["ee_pose"])
            result.append(d)
        return result


def delete_trajectory(traj_id: int) -> bool:
    with db_session() as conn:
        cursor = conn.execute("DELETE FROM trajectory WHERE id = ?", (traj_id,))
        return cursor.rowcount > 0
