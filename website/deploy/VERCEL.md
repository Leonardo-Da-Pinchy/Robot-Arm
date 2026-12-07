# Deploy the drawing studio

Use the existing Leonardo da Pinchy Vercel project. Set its root directory to
`website` and framework to Next.js. The studio lives at `/studio`. Rewrites
send the catalog, job pages, static Flask assets and robot API to the Python
function. Keep the default Next.js install and build commands.

Connect Neon through Vercel Marketplace. Set the pooled TLS connection string
as `DATABASE_URL`. Give previews a separate database and robot credential.
In Production, set `PINCHY_ROBOT_TOKEN_SHA256` to the SHA-256 hex digest of
the Jetson's existing bearer token. Keep the raw token on the Jetson.
Vercel disables the development catalog and assumed-online flags.

For cutover, stop submissions and the bridge, take a consistent SQLite backup
with SQLite's .backup command, and retain the original. With the destination
DATABASE_URL set and website requirements installed, run this from website:

    python -m app.tools.import_sqlite /path/to/backup.sqlite3

The import requires an empty target and preserves job IDs, cancellation
hashes, catalog, leases, queue order and timeline. For an empty installation
the app initializes its schema on first startup. Upload the robot catalog at
the first attended session.

Deploy a preview first. Check /healthz, /studio, the catalog, a test submission,
queue movement and cancellation with the isolated preview database. Verify the
per-IP limit through the hosting proxy. Promote after checking the preview.

At the robot, start the bridge in the foreground for each attended session:

    ros2 run pinchy_web_bridge web_bridge --server https://YOUR-PRODUCTION-HOST

Press Ctrl+C when leaving. Jobs can queue against the stored catalog between
sessions. Keep production credentials and the physical robot off preview deployments.
