#!/bin/sh
set -eu
umask 077
: "${DATABASE_URL:?Set the PostgreSQL connection URL}"
DEST=${PINCHY_BACKUP_DIR:-/var/lib/pinchy/backups}
mkdir -p "$DEST"
out="$DEST/pinchy-$(date +%Y%m%d).dump"
trap 'rm -f "$out.tmp"' EXIT
PGDATABASE="$DATABASE_URL" pg_dump --format=custom --file="$out.tmp"
mv "$out.tmp" "$out"
find "$DEST" -name 'pinchy-*.dump' -mtime +14 -delete
