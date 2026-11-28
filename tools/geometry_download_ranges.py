"""Resume large public archives with bounded parallel HTTP ranges and final MD5.

Use only when no other downloader is writing the same .partial files. Range parts
are retained across interruptions; only a publisher-verified archive is promoted.
"""
import argparse,json,time,urllib.request
from concurrent.futures import ThreadPoolExecutor,as_completed
from pathlib import Path
from geometry_data_audit import digest

def fetch(url,start,end,path):
    expected=end-start+1
    if path.exists() and path.stat().st_size==expected:return
    for attempt in range(4):
        try:
            req=urllib.request.Request(url,headers={'Range':f'bytes={start}-{end}'})
            with urllib.request.urlopen(req,timeout=60) as response:
                if response.status!=206 or response.headers.get('Content-Range')!=f'bytes {start}-{end}/{response.headers.get("Content-Range","").split("/")[-1]}':
                    raise ValueError('Server ignored or changed range')
                with path.open('wb') as f:
                    while True:
                        block=response.read1(1024*1024)
                        if not block:break
                        f.write(block)
            if path.stat().st_size!=expected:raise ValueError('Truncated range')
            return
        except Exception:
            if attempt==3:raise
            time.sleep(2*(attempt+1))

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('folder',type=Path);ap.add_argument('--workers',type=int,default=20)
    args=ap.parse_args();folder=args.folder;parts=folder/'range-parts';parts.mkdir(exist_ok=True)
    entries=json.loads((folder/'zenodo-record.json').read_text())['files'];jobs=[];pending=[]
    for entry in entries:
        path=folder/entry['key'];algorithm,checksum=entry['checksum'].split(':')
        if path.exists() and path.stat().st_size==entry['size'] and digest(path,algorithm)==checksum:continue
        partial=path.with_suffix(path.suffix+'.partial');offset=partial.stat().st_size if partial.exists() else 0
        chunks=[]
        for start in range(offset,entry['size'],4*1024*1024):
            end=min(entry['size']-1,start+4*1024*1024-1);part=parts/f'{entry["key"]}.{start}-{end}'
            jobs.append((entry['links']['self'],start,end,part));chunks.append(part)
        pending.append((entry,partial,path,chunks))
    with ThreadPoolExecutor(max_workers=max(1,min(24,args.workers))) as pool:
        futures={pool.submit(fetch,*job):job[3].name for job in jobs}
        for f in as_completed(futures):f.result();print('RANGE',futures[f],flush=True)
    for entry,partial,path,chunks in pending:
        # Assemble separately so a failed final checksum never destroys the prefix.
        assembled=path.with_suffix(path.suffix+'.assembling')
        with assembled.open('wb') as out:
            for piece in ([partial] if partial.exists() else [])+chunks:
                with piece.open('rb') as src:
                    for block in iter(lambda:src.read(1024*1024),b''):out.write(block)
        algorithm,checksum=entry['checksum'].split(':')
        if assembled.stat().st_size!=entry['size'] or digest(assembled,algorithm)!=checksum:raise ValueError('Final checksum mismatch: '+entry['key'])
        assembled.replace(path);print('VERIFIED',entry['key'],flush=True)
        if partial.exists():partial.unlink()
        for part in chunks:part.unlink()

if __name__=='__main__':main()
