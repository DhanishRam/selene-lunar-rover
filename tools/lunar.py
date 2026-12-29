"""Offline SELENE 5 terrain. A 1 m planning grid samples a published 5 m LDEM."""
import hashlib
import json
from pathlib import Path

import numpy as np

SITES = ('Site01', 'Site04', 'Site20', 'Site23')
DATA = Path(__file__).resolve().parents[1] / 'data/lunar'


def native(site, tile, product='elevation'):
    """Return south-first metres, native XY centre, immutable source metadata."""
    if site not in SITES or not isinstance(tile, (int, np.integer)) or not 1 <= tile <= 25:
        raise ValueError('Choose a published site and an integer tile in 1..25')
    prefix = site + {'elevation': '', 'counts': '-counts', 'rms': '-rms'}[product]
    meta = json.loads((DATA / (prefix + '.json')).read_text())
    data = (DATA / (prefix + '.f32')).read_bytes()
    if hashlib.sha256(data).hexdigest() != meta['windows_sha256']:
        raise ValueError(f'Invalid {site} data')
    if meta['scale'] != [5, 5, 0] or meta['params'] != [-90, 0, 1, 0, 0, 1737400, 1737400, 0]:
        raise ValueError('Unsupported projection')
    z = np.frombuffer(data, dtype='<f4').reshape(25, 11, 13)[tile-1, ::-1].astype(float)
    col, row = meta['center_col_row'][tile-1]
    xy = np.array(meta['tiepoint'][3:5]) + 5*np.array([col + .5, -row - .5])
    return z, xy, meta


def latlon(x, y):
    """Inverse south polar stereographic on a 1,737,400 m sphere, east-positive."""
    return (np.degrees(2*np.arctan(np.hypot(x, y)/3474800)) - 90,
            np.degrees(np.arctan2(x, y)))


def survey(z):
    """Fit native 3 by 3 least-squares planes before bilinear interpolation."""
    z = np.asarray(z, dtype=float)
    if z.shape != (11, 13):
        raise ValueError('Expected an 11 by 13 native patch, south first')
    win = np.lib.stride_tricks.sliding_window_view(z, (3, 3))
    mean = win.mean(axis=(-1, -2))
    gx = (win[..., 2] - win[..., 0]).sum(axis=-1) / 30
    gy = (win[..., 2, :] - win[..., 0, :]).sum(axis=-1) / 30
    delta = np.array([-5, 0, 5])
    err = (win - mean[..., None, None] - gx[..., None, None] * delta
           - gy[..., None, None] * delta[:, None])
    rough = np.sqrt((err**2).mean(axis=(-1, -2)))
    X, Y = np.meshgrid(np.arange(37), np.arange(25))
    i, dy = np.divmod(Y - 12 + 20, 5)
    j, dx = np.divmod(X - 18 + 25, 5)
    dy, dx = dy/5, dx/5

    def sample(a):
        return ((1-dy)*((1-dx)*a[i,j]+dx*a[i,j+1])
                + dy*((1-dx)*a[i+1,j]+dx*a[i+1,j+1]))

    Z, gx, gy, rough = map(sample, (z[1:-1, 1:-1], gx, gy, rough))
    missing = ~np.isfinite(Z + gx + gy + rough)
    for a in Z, gx, gy, rough:
        a[missing] = 0.  # Finite placeholders in cells which are always excluded.
    slope = np.hypot(gx, gy)
    angle = np.degrees(np.arctan(slope))
    normals = np.stack((-gx, -gy, np.ones_like(Z)), -1) / np.sqrt(1+slope[..., None]**2)
    hazard = np.zeros_like(X, dtype=np.uint8)
    hazard[(angle >= 8) | (rough >= .4)] = 1
    hazard[(angle >= 15) | (rough >= 1)] = 2
    hazard[missing] = 3
    hazard[(X == 0) | (Y == 0) | (X == 36) | (Y == 24)] = 4
    blocked = hazard >= 2
    near = np.lib.stride_tricks.sliding_window_view(np.pad(blocked, 1), (3, 3)).any(axis=(-1,-2))
    penalty = 1.5*slope + .7*rough + 3*near
    return dict(X=X, Y=Y, z=Z, slope=slope, slopeDeg=angle, normals=normals,
                roughness=rough, hazard=hazard, blocked=blocked, missing=missing,
                penalty=penalty, traversability=(~blocked)/(1+penalty),
                rocks=np.zeros_like(blocked), start=np.array([2,12]), goal=np.array([34,12]))


def terrain(site='Site01', tile=1):
    z, center, meta = native(site, tile)
    d = survey(z)
    d.update(site=site, tile=tile, native=z, centerXY=center, centerLatLon=latlon(*center),
             source=meta['source_url'], resolution=5., spacing=1.)
    return d


def support(site='Site01', tile=13):
    """Independent native count and uncertainty layers. Never fed to control."""
    z, center, _ = native(site, tile)
    count, xy1, _ = native(site, tile, 'counts')
    rms, xy2, _ = native(site, tile, 'rms')
    if not np.array_equal(center, xy1) or not np.array_equal(center, xy2):
        raise ValueError('Misregistered quality layers')
    return dict(count=count, rms=rms, z=z)
