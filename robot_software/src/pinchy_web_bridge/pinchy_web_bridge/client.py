"""Outbound HTTPS to the drawing website. Nothing here listens or moves the arm."""
import json
import ssl
from http.client import HTTPException
from urllib.error import HTTPError
from urllib.parse import urlparse, quote
from urllib.request import Request, build_opener, HTTPRedirectHandler, HTTPSHandler, HTTPHandler

MAX_RESPONSE = 1_000_000
LOCAL_HOSTS = {'127.0.0.1', 'localhost', '::1'}


class Transient(Exception):
    """Network trouble or a 5xx: retry later with backoff."""


class Refused(Exception):
    """A 4xx the bridge did not expect: log it, do not act on the body."""
    def __init__(self, status, text):
        super().__init__(f'HTTP {status}: {text[:200]}')
        self.status = status


class NoRedirects(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise Refused(code, 'Redirects are not followed; fix the server URL')


def check_base(url, allow_insecure_localhost=False):
    parsed = urlparse(url)
    if parsed.username or parsed.password or parsed.query or parsed.fragment or not parsed.hostname:
        raise ValueError('Server URL must be a plain https://host[:port][/path] address')
    if parsed.scheme == 'https' or (parsed.scheme == 'http' and allow_insecure_localhost and parsed.hostname in LOCAL_HOSTS):
        return url.rstrip('/')
    raise ValueError('Server URL must use HTTPS (plain HTTP only to this computer, with --allow-insecure-localhost)')


class Client:
    def __init__(self, base_url, token, allow_insecure_localhost=False, timeout=10.):
        if not token or any(c.isspace() for c in token):
            raise ValueError('Robot token is empty or contains whitespace')
        self.base = check_base(base_url, allow_insecure_localhost)
        self.token = token
        self.timeout = timeout
        self.opener = build_opener(NoRedirects(), HTTPHandler(), HTTPSHandler(context=ssl.create_default_context()))

    def request(self, method, path, body=None):
        """Returns (status, JSON object or None) for 2xx, 409 and 422. Raises Transient or Refused otherwise."""
        data = None if body is None else json.dumps(body, ensure_ascii=False).encode()
        headers = {'Authorization': 'Bearer ' + self.token, 'Accept': 'application/json'}
        if data is not None:
            headers['Content-Type'] = 'application/json'
        request = Request(self.base + path, data=data, method=method, headers=headers)
        try:
            with self.opener.open(request, timeout=self.timeout) as response:
                status, raw = response.status, response.read(MAX_RESPONSE + 1)
        except HTTPError as error:
            status, raw = error.code, error.read(MAX_RESPONSE + 1)
            if status >= 500:
                raise Transient(f'HTTP {status}') from None
            if status not in (409, 422):
                raise Refused(status, raw.decode('utf-8', 'replace')) from None
        except (OSError, HTTPException) as error:  # URLError, timeouts, dropped connections, garbled replies
            raise Transient(str(getattr(error, 'reason', error))) from None
        if len(raw) > MAX_RESPONSE:
            raise Refused(status, 'Response larger than 1 MB')
        if not raw.strip():
            return status, None
        try:  # lenient on purpose: a job with NaN must arrive to be rejected by its ID, not re-offered forever
            answer = json.loads(raw)
        except ValueError:
            raise Refused(status, 'Response is not JSON') from None
        if not isinstance(answer, dict):  # every robot endpoint answers with an object
            raise Refused(status, 'Response is not a JSON object')
        return status, answer

    # The five robot endpoints (website/PLAN.md section 3).
    def put_catalog(self, catalog):
        return self.request('PUT', '/api/robot/v1/catalog', catalog)

    def heartbeat(self, body):
        return self.request('POST', '/api/robot/v1/heartbeat', body)

    def next_job(self):
        return self.request('GET', '/api/robot/v1/jobs/next')

    def ack(self, job_id, lease_id, result, reason=''):
        return self.request('POST', f'/api/robot/v1/jobs/{quote(job_id, safe="")}/ack', dict(lease_id=lease_id, result=result, reason=reason))

    def events(self, job_id, events):
        return self.request('POST', f'/api/robot/v1/jobs/{quote(job_id, safe="")}/events', dict(events=events))
