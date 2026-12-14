"""SQLite 기록 (P04 6.4). 작업 스레드에서만 쓴다."""
import datetime
import json
import os
import sqlite3

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
    run_id TEXT PRIMARY KEY, started TEXT, ended TEXT,
    target_lab TEXT, result_lab TEXT, delta_e REAL, corrections INTEGER,
    passed INTEGER, fail_reason TEXT, final_code INTEGER);
CREATE TABLE IF NOT EXISTS pours (
    run_id TEXT, round INTEGER, source TEXT, planned_ml REAL, poured_ml REAL, shots INTEGER);
CREATE TABLE IF NOT EXISTS readings (
    run_id TEXT, role TEXT, round INTEGER, view_deg INTEGER,
    A_r REAL, A_g REAL, A_b REAL, L REAL, a REAL, b REAL, level_ml REAL, image_path TEXT);
CREATE TABLE IF NOT EXISTS events (
    run_id TEXT, time TEXT, state TEXT, code INTEGER, message TEXT);
"""


def _now():
    return datetime.datetime.now().isoformat(timespec='seconds')


class Db:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        self.con = sqlite3.connect(path)
        self.con.executescript(SCHEMA)
        self.con.commit()

    def start_run(self, run_id, target_lab=None):
        self.con.execute('INSERT OR REPLACE INTO runs (run_id, started, target_lab) VALUES (?,?,?)',
                         (run_id, _now(), json.dumps(list(target_lab)) if target_lab is not None else None))
        self.con.commit()

    def set_target(self, run_id, target_lab):
        self.con.execute('UPDATE runs SET target_lab=? WHERE run_id=?',
                         (json.dumps([float(v) for v in target_lab]), run_id))
        self.con.commit()

    def finish_run(self, run_id, result_lab, delta_e, corrections, passed, fail_reason, final_code):
        self.con.execute(
            'UPDATE runs SET ended=?, result_lab=?, delta_e=?, corrections=?, passed=?, '
            'fail_reason=?, final_code=? WHERE run_id=?',
            (_now(), json.dumps([float(v) for v in result_lab]) if result_lab is not None else None,
             delta_e, corrections, int(passed), fail_reason, int(final_code), run_id))
        self.con.commit()

    def add_pour(self, run_id, round_, source, planned_ml, poured_ml, shots=1):
        self.con.execute('INSERT INTO pours VALUES (?,?,?,?,?,?)',
                         (run_id, round_, source, planned_ml, poured_ml, shots))
        self.con.commit()

    def add_reading(self, run_id, role, round_, view_deg, reading):
        a, lab = list(reading.absorbance), list(reading.lab)
        self.con.execute('INSERT INTO readings VALUES (?,?,?,?,?,?,?,?,?,?,?,?)',
                         (run_id, role, round_, view_deg, *a, *lab, reading.level_ml, reading.image_path))
        self.con.commit()

    def add_event(self, run_id, state, code, message=''):
        self.con.execute('INSERT INTO events VALUES (?,?,?,?,?)',
                         (run_id, _now(), state, int(code), message))
        self.con.commit()

    def close(self):
        self.con.close()
