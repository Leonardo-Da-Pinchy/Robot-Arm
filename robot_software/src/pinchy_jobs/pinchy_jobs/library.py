"""Selectable complete-run library and bounded read-only HTTPS import adapter."""
import copy,json,os,ssl,time
from pathlib import Path
from urllib.parse import urlparse,urljoin
from urllib.request import Request,urlopen,HTTPRedirectHandler,build_opener,HTTPSHandler
from pinchy_motion.job_files import normalize

MAX_BYTES=1_000_000


class Library:
    def __init__(self):self.jobs={};self.states={}
    def put(self,job):
        job=normalize(job);identity=job['job_id'];self.jobs[identity]=copy.deepcopy(job);self.states[identity]='unplanned';return identity
    def get(self,identity):return copy.deepcopy(self.jobs[identity])
    def state(self,identity,value):
        if identity in self.jobs:self.states[identity]=value


def origin(url):
    p=urlparse(url)
    if p.scheme!='https' or not p.hostname or p.username is not None or p.password is not None or p.fragment:raise ValueError('Job endpoint must be HTTPS without credentials or fragments')
    return p.scheme,p.hostname,p.port or 443


class SameOriginRedirect(HTTPRedirectHandler):
    def redirect_request(self,req,fp,code,msg,headers,newurl):
        if origin(req.full_url)!=origin(newurl):raise ValueError('Cross-origin job redirect rejected')
        return super().redirect_request(req,fp,code,msg,headers,newurl)


def fetch_json(url,token=None):
    origin(url);headers={'Accept':'application/json'}
    if token:
        if any(c in token for c in '\r\n'):raise ValueError('Invalid authentication token')
        headers['Authorization']='Bearer '+token
    request=Request(url,headers=headers)
    opener=build_opener(SameOriginRedirect(),HTTPSHandler(context=ssl.create_default_context()))
    with opener.open(request,timeout=10) as response:
        if origin(response.url)!=origin(url):raise ValueError('Job response origin changed')
        if response.headers.get('Content-Length') and int(response.headers['Content-Length'])>MAX_BYTES:raise ValueError('Remote JSON exceeds 1 MB')
        raw=response.read(MAX_BYTES+1)
        if len(raw)>MAX_BYTES:raise ValueError('Remote JSON exceeds 1 MB')
    return json.loads(raw)


def fetch_jobs(endpoint,token=None,fetch=fetch_json):
    """Provisional contract: {jobs:[inline manifest | {job_id,name,url}]}.

    Import is read-only, never claims/executes jobs or evaluates remote filenames.
    All downloads must stay on the endpoint origin and normalize as inline data.
    """
    deadline=time.monotonic()+30.
    expected=origin(endpoint);index=fetch(endpoint,token)
    if not isinstance(index,dict) or set(index)!={'jobs'} or not isinstance(index['jobs'],list) or len(index['jobs'])>32:raise ValueError('Endpoint needs {jobs:[...]} with at most 32 complete runs')
    jobs=[];ids=set();total=0
    for entry in index['jobs']:
        if time.monotonic()>deadline:raise TimeoutError('HTTPS catalog import exceeded 30-second budget')
        if not isinstance(entry,dict):raise ValueError('Invalid remote job entry')
        declared=entry.get('job_id')
        if 'url' in entry:
            if set(entry)-{'job_id','name','url'} or not isinstance(entry['url'],str):raise ValueError('Invalid remote job descriptor')
            url=urljoin(endpoint,entry['url'])
            if origin(url)!=expected:raise ValueError('Cross-origin job download rejected')
            entry=fetch(url,token)
        job=normalize(entry)
        if declared is not None and declared!=job['job_id']:raise ValueError('Downloaded job ID does not match the listing')
        if job['job_id'] in ids:raise ValueError('Duplicate remote job ID')
        ids.add(job['job_id']);total+=len(json.dumps(job).encode())
        if total>8_000_000:raise ValueError('Job catalog exceeds 8 MB')
        jobs.append(job)
    if time.monotonic()>deadline:raise TimeoutError('HTTPS catalog import exceeded 30-second budget')
    return jobs
