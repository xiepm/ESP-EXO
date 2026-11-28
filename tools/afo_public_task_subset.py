"""Fetch explicitly selected continuous trials via checked HTTP Range ZIP reads.

No whole-archive download, no extraction of untrusted archive paths. ZIP CRC is
verified by zipfile; archive publisher checksum is recorded but cannot be
verified without downloading the whole archive. Member SHA256 is recorded.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import time
import urllib.request
import zipfile

URL = 'https://repository.gatech.edu/server/api/core/bitstreams/e9e74581-2f56-4087-ad6a-02adb00a3b43/content'
SIZE = 12604936224


class RangeFile(io.RawIOBase):
    def __init__(self, url, size):
        self.url, self.size, self.pos = url, size, 0
        self.transferred = 0
    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos
    def seek(self, offset, whence=0):
        self.pos = offset if whence == 0 else self.pos + offset if whence == 1 else self.size + offset
        return self.pos
    def read(self, count=-1):
        count = min(self.size-self.pos, count if count >= 0 else self.size-self.pos)
        if count <= 0: return b''
        if count > 128*1024*1024: raise ValueError('Unexpected oversized member/read')
        start, end = self.pos, self.pos+count-1
        for attempt in range(3):
            try:
                # Query identifies the range for intermediary HTTP caches.
                request = urllib.request.Request(self.url+f'?range={start}-{end}',
                    headers={'Range': f'bytes={start}-{end}'})
                with urllib.request.urlopen(request, timeout=45) as r:
                    expected = f'bytes {start}-{end}/{self.size}'
                    if r.status != 206 or r.headers.get('Content-Range') != expected:
                        raise ValueError(f'Unverified range: {r.status}, {r.headers.get("Content-Range")}')
                    data = r.read(count+1)
                if len(data) != count: raise ValueError('Truncated range')
                self.pos += count; self.transferred += count
                return data
            except (OSError, ValueError):
                if attempt == 2: raise
                time.sleep(1)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output',type=Path)
    ap.add_argument('--download', action='store_true', help='Fetch selected members, otherwise index only')
    ap.add_argument('--subjects', nargs='+', default=['BT18','BT19','BT20'])
    args=ap.parse_args(); args.output.mkdir(parents=True,exist_ok=True)
    stream=RangeFile(URL,SIZE)
    with zipfile.ZipFile(stream) as z:
        infos=z.infolist()
        (args.output/'archive-index.json').write_text(json.dumps([
            {'name':x.filename,'size':x.file_size,'compressed':x.compress_size,'crc32':x.CRC} for x in infos],indent=2))
        selected=[]
        for x in infos:
            p=Path(x.filename)
            if (p.name.lower() in ('exo.csv','activity_flag.csv') and
                any(s in p.parts for s in args.subjects) and
                any(p.parent.name.startswith(task) for task in
                    ('turn_and_step','cutting','meander','normal_walk','start_stop'))):
                selected.append(x)
        print(f'index: {len(infos)} members, selected: {len(selected)}',flush=True)
        manifest=[]
        for x in selected:
            # Local filenames use a hash, never archive-supplied paths.
            target=args.output/(hashlib.sha256(x.filename.encode()).hexdigest()[:16]+'.csv')
            if args.download:
                if not target.exists():
                    data=z.read(x);target.write_bytes(data)
                data=target.read_bytes()
                import zlib
                if len(data)!=x.file_size or zlib.crc32(data)!=x.CRC: raise ValueError('Member CRC mismatch')
                manifest.append({'member':x.filename,'local':target.name,'bytes':len(data),
                    'crc32':x.CRC,'sha256':hashlib.sha256(data).hexdigest()})
                (args.output/'members.json').write_text(json.dumps({'url':URL,'archive_bytes':SIZE,
                    'archive_checksum_verified':False,'member_crc_verified':True,
                    'members':manifest},indent=2))
                print(x.filename, len(data),flush=True)
        print('HTTP bytes fetched:',stream.transferred,flush=True)

if __name__=='__main__':main()
