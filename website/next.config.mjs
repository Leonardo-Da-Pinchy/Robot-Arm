// Local development only: with PINCHY_DEV_BACKEND set (e.g. http://127.0.0.1:8000, the Flask app), `next dev`
// forwards the backend's paths to it, as vercel.json's rewrites do on Vercel. Unset (Vercel), nothing changes.
const backend = process.env.PINCHY_DEV_BACKEND

export default {
  async rewrites() {
    if (!backend) return []
    return [
      { source: "/", destination: "/studio" },
      ...["/objects/:path*", "/draw/:path*", "/jobs/:path*", "/healthz", "/static/:path*", "/api/:path*"]
        .map(source => ({ source, destination: backend + source })),
    ]
  },
}
