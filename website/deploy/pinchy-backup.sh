#!/bin/sh
# Example daily backup of the SQLite database (run from cron or a systemd timer
# as the pinchy user). Keeps 14 days. `.backup` is safe while the app runs.
set -eu
DB=${PINCHY_DB_PATH:-/var/lib/pinchy/pinchy.sqlite3}
DEST=${PINCHY_BACKUP_DIR:-/var/lib/pinchy/backups}
mkdir -p "$DEST"
sqlite3 "$DB" ".backup '$DEST/pinchy-$(date +%Y%m%d).sqlite3'"
find "$DEST" -name 'pinchy-*.sqlite3' -mtime +14 -delete
