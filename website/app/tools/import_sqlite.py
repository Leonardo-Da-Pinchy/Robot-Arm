"""Import a read-only SQLite snapshot into a fresh PostgreSQL database."""

import argparse
import os
import sqlite3
from pathlib import Path

from psycopg import sql

from app.db import connect, init_db, transaction


def migrate(path, target):
    source = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
    try:
        source.execute("BEGIN")
        init_db(target)
        with transaction(target):
            for table in ("robot", "jobs", "leases", "job_events", "submit_log"):
                name = sql.Identifier(table)
                if table == "robot":
                    robot = target.execute("SELECT * FROM robot").fetchone()
                    if any(v is not None for k, v in robot.items() if k != "id"):
                        raise ValueError("Target robot record already contains data")
                    target.execute("DELETE FROM robot")
                elif target.execute(sql.SQL("SELECT 1 FROM {} LIMIT 1").format(name)).fetchone():
                    raise ValueError(f"Target table {table} already contains data")
                rows = source.execute(f"SELECT * FROM {table}")
                columns = [field[0] for field in rows.description]
                insert = sql.SQL("INSERT INTO {} ({}) VALUES ({})").format(
                    name, sql.SQL(", ").join(map(sql.Identifier, columns)),
                    sql.SQL(", ").join(sql.Placeholder() for _ in columns),
                )
                with target.cursor() as cursor:
                    cursor.executemany(insert, rows)
                if table == "jobs" and "queue_rank" not in columns:
                    target.execute("""WITH ranked AS (
                        SELECT job_id, row_number() OVER (ORDER BY created_at, job_id) AS rank FROM jobs
                    ) UPDATE jobs SET queue_rank = ranked.rank FROM ranked WHERE jobs.job_id = ranked.job_id""")
            target.execute("""SELECT setval(pg_get_serial_sequence('job_events','id'),
                              COALESCE(MAX(id), 1), MAX(id) IS NOT NULL) FROM job_events""")
    finally:
        source.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    with connect(os.environ["DATABASE_URL"]) as conn:
        migrate(parser.parse_args().snapshot, conn)
