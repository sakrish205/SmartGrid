"""Single-file incremental project storage, independent of Qt and geometry engines.

Stores only validated JSON and content-addressed binary chunks. This layer does
not deserialize application objects or grant route execution authority.
"""
from __future__ import annotations

import hashlib
import json
import os
import sqlite3
import tempfile
import uuid
from dataclasses import dataclass
from pathlib import Path

APP_ID = 0x53475244
SCHEMA = 1
CHUNK = 4 * 1024 * 1024
MAX_STATE = 16 * 1024 * 1024
MAX_ASSETS = 100_000
MAX_BYTES = 16 * 1024**3
DDL = (
    'CREATE TABLE project (singleton INTEGER PRIMARY KEY CHECK(singleton=1), project_id TEXT NOT NULL, mode TEXT NOT NULL, revision INTEGER NOT NULL, state TEXT NOT NULL)',
    'CREATE TABLE assets (digest TEXT PRIMARY KEY, size INTEGER NOT NULL)',
    'CREATE TABLE chunks (digest TEXT NOT NULL REFERENCES assets(digest) ON DELETE CASCADE, ordinal INTEGER NOT NULL, payload BLOB NOT NULL, PRIMARY KEY(digest,ordinal))',
)

class ProjectError(ValueError): pass

@dataclass(frozen=True)
class Snapshot:
    project_id: str
    mode: str
    revision: int
    state_json: str
    assets: tuple[str, ...]

    @classmethod
    def capture(cls, project_id, mode, revision, state, assets=()):
        text = json.dumps(state, sort_keys=True, separators=(',', ':'), allow_nan=False)
        return cls(project_id, mode, revision, text, tuple(sorted(set(assets))))

    def validate(self):
        try: uuid.UUID(self.project_id)
        except (ValueError, AttributeError, TypeError) as exc: raise ProjectError('Invalid project UUID') from exc
        if self.mode not in ('standard','factory') or type(self.revision) is not int or not 0 <= self.revision < 2**63:
            raise ProjectError('Invalid project mode or revision')
        if len(self.state_json.encode('utf-8')) > MAX_STATE: raise ProjectError('Project metadata too large')
        def bad(value): raise ProjectError('Nonfinite JSON value: '+value)
        value = json.loads(self.state_json, parse_constant=bad)
        if not isinstance(value,dict): raise ProjectError('Workspace state must be an object')
        if len(self.assets) > MAX_ASSETS or len(set(self.assets)) != len(self.assets): raise ProjectError('Invalid asset list')
        for h in self.assets:
            if not isinstance(h,str) or len(h)!=64 or any(c not in '0123456789abcdef' for c in h): raise ProjectError('Invalid asset hash')
        return value


def digest_file(path):
    h=hashlib.sha256()
    with open(path,'rb') as f:
        while block:=f.read(CHUNK): h.update(block)
    return h.hexdigest()


def _connect(path, readonly=False):
    p=Path(path).resolve()
    c=sqlite3.connect(p.as_uri()+('?mode=ro' if readonly else '?mode=rw'), uri=True, timeout=5, isolation_level=None)
    c.execute('PRAGMA trusted_schema=OFF')
    c.execute('PRAGMA foreign_keys=ON')
    c.execute('PRAGMA cell_size_check=ON')
    if readonly: c.execute('PRAGMA query_only=ON')
    return c


def _check_schema(c):
    if c.execute('PRAGMA application_id').fetchone()[0]!=APP_ID or c.execute('PRAGMA user_version').fetchone()[0]!=SCHEMA:
        raise ProjectError('Unsupported SmartGrid project format')
    # Reject views, triggers, virtual tables, extra indexes, modified schema.
    expected={s.split()[2]:s for s in DDL}
    rows=c.execute("SELECT type,name,sql FROM sqlite_schema WHERE name NOT LIKE 'sqlite_autoindex_%'").fetchall()
    if len(rows)!=len(expected) or any(t!='table' or expected.get(n)!=s for t,n,s in rows):
        raise ProjectError('Unexpected project schema')


def _write_asset(c, key, path):
    # Only used for absent content hashes; changed metadata never rewrites assets.
    size=Path(path).stat().st_size
    if size>MAX_BYTES: raise ProjectError('Asset too large')
    c.execute('INSERT INTO assets VALUES (?,?)',(key,size))
    h=hashlib.sha256(); total=0
    with open(path,'rb') as f:
        ordinal=0
        while block:=f.read(CHUNK):
            total+=len(block); h.update(block)
            if total>size: raise ProjectError('Asset changed during save')
            c.execute('INSERT INTO chunks VALUES (?,?,?)',(key,ordinal,block)); ordinal+=1
    if total!=size or h.hexdigest()!=key: raise ProjectError('Asset changed or hash mismatch')


def _read_snapshot(c):
    size=c.execute('SELECT length(CAST(state AS BLOB)) FROM project WHERE singleton=1').fetchone()
    if size is None or not isinstance(size[0],int) or size[0]>MAX_STATE+MAX_ASSETS*70+1024: raise ProjectError('Invalid or oversized project record')
    row=c.execute('SELECT project_id,mode,revision,state FROM project WHERE singleton=1').fetchone()
    if row is None: raise ProjectError('Missing project record')
    envelope=json.loads(row[3]);
    if not isinstance(envelope,dict) or set(envelope)!= {'state','assets'}: raise ProjectError('Invalid state envelope')
    snap=Snapshot(row[0],row[1],row[2],json.dumps(envelope['state'],sort_keys=True,separators=(',', ':'),allow_nan=False),tuple(envelope['assets']))
    snap.validate(); return snap


def _verify_asset(c, key, output=None):
    row=c.execute('SELECT size FROM assets WHERE digest=?',(key,)).fetchone()
    if row is None or type(row[0]) is not int or not 0<=row[0]<=MAX_BYTES: raise ProjectError('Missing or invalid asset')
    size=row[0]; total=0; h=hashlib.sha256(); count=0
    # Check sizes before materializing BLOBs from untrusted files.
    for ordinal, length in c.execute('SELECT ordinal,length(payload) FROM chunks WHERE digest=? ORDER BY ordinal',(key,)):
        if ordinal!=count or not 0<length<=CHUNK or total+length>size: raise ProjectError('Invalid asset chunk')
        block=c.execute('SELECT payload FROM chunks WHERE digest=? AND ordinal=?',(key,ordinal)).fetchone()[0]
        if not isinstance(block,bytes) or len(block)!=length: raise ProjectError('Invalid asset payload')
        total+=len(block); h.update(block); count+=1
        if output is not None: output.write(block)
    if total!=size or h.hexdigest()!=key: raise ProjectError('Asset integrity failure')
    return total


def create(path, snapshot, sources):
    """Create/Save As atomically; refuse to overwrite an existing destination."""
    target=Path(path).resolve(); target.parent.mkdir(parents=True,exist_ok=True)
    if target.exists(): raise FileExistsError(target)
    fd,tmp=tempfile.mkstemp(prefix='.sgproj-',suffix='.tmp',dir=target.parent);os.close(fd)
    try:
        c=sqlite3.connect(tmp,isolation_level=None)
        try:
            c.execute('PRAGMA foreign_keys=ON');c.execute('PRAGMA journal_mode=DELETE');c.execute('PRAGMA synchronous=FULL')
            c.execute(f'PRAGMA application_id={APP_ID}');c.execute(f'PRAGMA user_version={SCHEMA}')
            for ddl in DDL: c.execute(ddl)
            _save(c,snapshot,sources,None)
        finally: c.close()
        read(tmp,verify=True)
        # Hard link publishes without clobbering a concurrently created file.
        os.link(tmp,target)
    finally:
        Path(tmp).unlink(missing_ok=True)


def _save(c, snapshot, sources, expected_revision):
    state=snapshot.validate()
    c.execute('BEGIN IMMEDIATE')
    try:
        if expected_revision is not None:
            old=_read_snapshot(c)
            if (old.project_id,old.mode,old.revision)!=(snapshot.project_id,snapshot.mode,expected_revision) or snapshot.revision<=old.revision:
                raise ProjectError('Project changed externally or stale save request')
        for key in snapshot.assets:
            if c.execute('SELECT 1 FROM assets WHERE digest=?',(key,)).fetchone() is None:
                if key not in sources: raise ProjectError('Missing new asset source')
                _write_asset(c,key,sources[key])
        envelope=json.dumps({'state':state,'assets':snapshot.assets},sort_keys=True,separators=(',',':'),allow_nan=False)
        c.execute('INSERT OR REPLACE INTO project VALUES (1,?,?,?,?)',(snapshot.project_id,snapshot.mode,snapshot.revision,envelope))
        # Only current assets are persisted; old versions aren't recovery history.
        keep=set(snapshot.assets)
        for (key,) in c.execute('SELECT digest FROM assets').fetchall():
            if key not in keep: c.execute('DELETE FROM assets WHERE digest=?',(key,))
        c.commit()
    except BaseException:
        c.rollback();raise


def save(path,snapshot,sources,expected_revision):
    if type(expected_revision) is not int: raise ProjectError('Expected revision required')
    c=_connect(path)
    try:
        _check_schema(c)
        c.execute('PRAGMA journal_mode=DELETE');c.execute('PRAGMA synchronous=FULL')
        _save(c,snapshot,sources,expected_revision)
    finally: c.close()


def read(path,verify=True):
    c=_connect(path,True)
    try:
        c.execute('BEGIN');_check_schema(c); snap=_read_snapshot(c)
        if c.execute('SELECT count(*) FROM assets').fetchone()[0]>MAX_ASSETS: raise ProjectError('Too many assets')
        actual={r[0] for r in c.execute('SELECT digest FROM assets')}
        if actual!=set(snap.assets): raise ProjectError('Asset inventory mismatch')
        if verify:
            total=0
            for key in snap.assets:
                total+=_verify_asset(c,key)
                if total>MAX_BYTES: raise ProjectError('Project assets exceed resource limit')
        return snap
    finally:c.close()


def extract_asset(path,key,destination):
    """Extract to caller-selected path, not a filename supplied by the project."""
    target=Path(destination); fd,tmp=tempfile.mkstemp(prefix='.sgasset-',dir=target.parent)
    try:
        with os.fdopen(fd,'wb') as out:
            c=_connect(path,True)
            try:
                c.execute('BEGIN');_check_schema(c)
                if key not in _read_snapshot(c).assets: raise ProjectError('Unreferenced asset')
                _verify_asset(c,key,out);out.flush();os.fsync(out.fileno())
            finally:c.close()
        os.replace(tmp,target)
    finally:Path(tmp).unlink(missing_ok=True)
