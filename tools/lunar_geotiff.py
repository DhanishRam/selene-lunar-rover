"""Lossless, narrow reader for the NASA PGDA 78 / SiteXX 5 m float GeoTIFFs.

This is designed for the exact, checksummed products in data/lunar.
Do not use it as a general TIFF decoder. Unknown formats fail closed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
MANIFESTS = ROOT / 'data/lunar'
SITES = ('Site01', 'Site04', 'Site20', 'Site23')
PRODUCTS = {'surf': '', 'ldec': '-counts', 'toterr': '-rms'}


def raster(data):
    if data[:4] != b'II*\x00':
        raise ValueError('Expected a little-endian classic GeoTIFF')
    offset = struct.unpack_from('<I',data,4)[0]
    tags = {}
    for k in range(struct.unpack_from('<H',data,offset)[0]):
        pos=offset+2+12*k
        tag,kind,count,value=struct.unpack_from('<HHII',data,pos)
        f={2:'s',3:'H',4:'I',12:'d'}[kind]
        fmt=f'<{count}{f}'
        v=struct.unpack_from(fmt,data,pos+8 if struct.calcsize(fmt)<=4 else value)
        tags[tag]=v[0].rstrip(b'\x00').decode('utf8') if kind==2 else list(v)
    w,h=tags[256][0],tags[257][0]
    if any(tags[k][0]!=v for k,v in [(258,32),(259,1),(277,1),(278,1),(339,3)]):
        raise ValueError('Expected uncompressed one-row float32 strips')
    if len(tags[273])!=h or len(tags[279])!=h or min(tags[279])!=4*w or max(tags[279])!=4*w:
        raise ValueError('Missing, malformed or short strips')
    centers=[(w*i//6,h*j//6) for j in range(1,6) for i in range(1,6)]
    raw=bytearray()
    for col,row in centers:
        # Store each crop in source order, north to south.
        for r in range(row-5,row+6):
            start=tags[273][r]+4*(col-6)
            raw+=data[start:start+52]
    if len(raw)!=25*11*13*4:
        raise ValueError('Truncated window')
    info=dict(source_sha256=hashlib.sha256(data).hexdigest(),source_bytes=len(data),
              cols=w, rows=h, center_col_row=centers,
              windows_sha256=hashlib.sha256(raw).hexdigest(),
              scale=tags[33550],tiepoint=tags[33922],keys=tags[34735],
              params=tags[34736],text=tags[34737],nodata=tags.get(42113),gdal=tags.get(42112))
    return info, bytes(raw)


def download(site, folder, product="surf"):
    """Preserve original bytes in the ignored results tree. Verify before use."""
    meta = json.loads((MANIFESTS / (site + PRODUCTS[product] + '.json')).read_text())
    name = f'{site}_final_adj_5mpp_{product}.tif'
    url = f'https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/{site}/{name}'
    if meta['source_url'] != url:
        raise ValueError('Unexpected source URL')
    folder.mkdir(parents=True, exist_ok=True)
    dest = folder / name
    if not dest.exists():
        with urllib.request.urlopen(url, timeout=180) as req:
            data = req.read(meta['source_bytes'] + 1)
        if hashlib.sha256(data).hexdigest() != meta['source_sha256']:
            raise ValueError('Source changed. Check provenance before updating any file.')
        with tempfile.NamedTemporaryFile(dir=folder, delete=False) as tmp:
            tmp.write(data)
        Path(tmp.name).replace(dest)
    data = dest.read_bytes()
    if hashlib.sha256(data).hexdigest() != meta['source_sha256']:
        raise ValueError(f'Invalid cached source {dest}. Move it aside before retrying.')
    got, raw = raster(data)
    for key, value in got.items():
        if json.loads(json.dumps(value)) != meta[key]:
            raise ValueError(f'Source mismatch in {key}')
    return raw


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--site', choices=SITES, action='append', help='repeatable, default all')
    ap.add_argument('--product', choices=PRODUCTS, action='append', help='repeatable, default all')
    ap.add_argument('--cache', type=Path, default=ROOT / 'results/lunar/original')
    ap.add_argument('--rebuild', action='store_true', help='restore checked windows from source')
    args = ap.parse_args()
    for site in args.site or SITES:
        for product in args.product or PRODUCTS:
            raw = download(site, args.cache, product)
            dst = MANIFESTS / (site + PRODUCTS[product] + '.f32')
            if args.rebuild:
                dst.write_bytes(raw)
            if raw != dst.read_bytes():
                raise ValueError(f'Crop mismatch for {site} {product}')
            print(site, product, hashlib.sha256(raw).hexdigest(), 'matched 25 native crops')


if __name__ == '__main__':
    main()
