# Example VM deployment (not deployed)

Hosting is still undecided (PLAN.md milestone M0/M8). These files show the
recommended setup, a small VM with gunicorn, Caddy and SQLite. Nothing here has
been deployed or tested on a real host.

| File | What it is |
| --- | --- |
| `pinchy-web.service` | systemd unit running gunicorn on `127.0.0.1:8000` |
| `Caddyfile` | Caddy reverse proxy with automatic HTTPS and a 1 MB body limit |
| `pinchy-backup.sh` | daily `sqlite3 .backup`, keeping 14 days |

## Steps (Debian/Ubuntu VM)

```sh
sudo useradd --system --home /opt/pinchy --shell /usr/sbin/nologin pinchy
sudo mkdir -p /opt/pinchy && sudo cp -r website /opt/pinchy/
sudo python3 -m venv /opt/pinchy/venv
sudo /opt/pinchy/venv/bin/pip install -r /opt/pinchy/website/requirements.txt gunicorn
sudo cp /opt/pinchy/website/deploy/pinchy-web.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now pinchy-web
# Caddy: install it, put the Caddyfile in /etc/caddy/Caddyfile with your domain, then
sudo systemctl reload caddy
```

Create the robot token once (it is printed once; only its SHA-256 is stored),
and put it on the Jetson in `~/.config/pinchy/web_bridge.token` (`chmod 600`):

```sh
cd /opt/pinchy/website
sudo -u pinchy env PINCHY_DB_PATH=/var/lib/pinchy/pinchy.sqlite3 \
  /opt/pinchy/venv/bin/flask --app app robot create-token
```

Check it: `curl https://draw.example.org/healthz`, then run
`tools/fake_robot.py --url https://draw.example.org --token-file ...` from
another network (the M8 "done when").

## Notes

- Only `website/` needs to be on the server; the schemas are vendored in
  `app/schemas/`. Do **not** set `PINCHY_DEV_SEED_CATALOG` in production: the
  robot uploads the real catalog.
- Keep access logs off (gunicorn and Caddy): they would store IP addresses and
  the private status-link keys.
- `PINCHY_TRUST_PROXY_HOPS=1` must match the number of proxies in front of
  gunicorn, or the per-IP limit sees the proxy's address (or a spoofed one).
