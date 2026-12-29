"""Run from repository root with python3 -m unittest discover -s tests -p testLunar.py -v."""
from pathlib import Path
import hashlib
import json
import struct
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from tools import lunar, lunar_geotiff


class TestLunar(unittest.TestCase):
    def test_true_scale_and_orientation(self):
        x,y = np.meshgrid(np.arange(-30,31,5), np.arange(-25,26,5))
        d = lunar.survey(5+.1*x-.2*y)
        np.testing.assert_allclose(d['z'], 5+.1*(d['X']-18)-.2*(d['Y']-12), atol=1e-12)
        np.testing.assert_allclose(d['slope'], np.hypot(.1,.2), atol=1e-14)
        np.testing.assert_allclose(d['normals'][0,0], [-.1,.2,1]/np.sqrt(1.05))
        self.assertLess(d['roughness'].max(), 1e-14)
        self.assertTrue((d['hazard'][1:-1,1:-1] == 1).all())
        self.assertTrue(lunar.survey(.4*x)['blocked'].all())
        self.assertFalse(lunar.survey(0*x)['blocked'][1:-1,1:-1].any())

    def test_unknown_is_never_drivable(self):
        z = np.zeros((11,13))
        z[5,6] = np.nan
        d = lunar.survey(z)
        self.assertTrue(d['missing'][12,18])
        self.assertTrue(d['blocked'][d['missing']].all())
        self.assertTrue(np.isfinite(d['z']).all())
        self.assertFalse(d['traversability'][d['missing']].any())

    def test_analytical_curvature(self):
        x,y = np.meshgrid(np.arange(-30,31,5), np.arange(-25,26,5))
        d = lunar.survey((x/5)**2)
        self.assertAlmostEqual(d['roughness'][12,18], np.sqrt(2)/3)
        self.assertAlmostEqual(d['slope'][12,18], 0)
        self.assertEqual(d['hazard'][12,18], 1)

    def test_source_roundtrip(self):
        # Check interpolated values against the native centre pixel and a
        # separate least-squares solution on the original pixels.
        d = lunar.terrain('Site01',13)
        np.testing.assert_allclose(d['centerXY'], [-10997.5, -12002.5])
        self.assertEqual(d['z'][12,18], 1944.76708984375)
        xx,yy=np.meshgrid([-5,0,5],[-5,0,5])
        basis=np.column_stack([xx.ravel(), yy.ravel(), np.ones(9)])
        h=d['native'][4:7,5:8].ravel()
        beta=np.linalg.lstsq(basis,h,rcond=None)[0]
        self.assertAlmostEqual(d['slope'][12,18],np.linalg.norm(beta[:2]))
        self.assertAlmostEqual(d['roughness'][12,18],np.sqrt(np.mean((basis@beta-h)**2)))
        self.assertAlmostEqual(d['z'][7,15], .6*d['native'][4,5]+.4*d['native'][4,6])

    def test_coordinates(self):
        self.assertEqual(lunar.latlon(0.,0.),(-90.,0.))
        for site in lunar.SITES:
            for tile in range(1,26):
                d=lunar.terrain(site,tile)
                lat,lon=np.radians(d['centerLatLon'])
                rho=3474800*np.tan((lat+np.pi/2)/2)
                np.testing.assert_allclose(d['centerXY'],[rho*np.sin(lon),rho*np.cos(lon)],atol=1e-8)
                self.assertEqual(d['z'].shape,(25,37))
                self.assertTrue((d['blocked'][d['missing']]).all())
                self.assertTrue(np.isfinite(d['penalty']).all())
                np.testing.assert_allclose(np.linalg.norm(d['normals'],axis=-1),1,atol=1e-14)

    def test_registered_scientific_products(self):
        occupied = spots = 0
        all_rms = []
        for site in lunar.SITES:
            for tile in range(1,26):
                q = lunar.support(site,tile)
                self.assertTrue((np.isfinite(q['count']) & (q['count'] >= 0)).all())
                self.assertTrue((q['count'] == np.floor(q['count'])).all())
                self.assertTrue((np.isfinite(q['rms']) & (q['rms'] > 0)).all())
                occupied += np.count_nonzero(q['count'])
                spots += int(q['count'].sum())
                all_rms.append(q['rms'])
        self.assertEqual((occupied,spots),(1304,1369))
        self.assertAlmostEqual(np.median(all_rms),.43534288)
        for meta in lunar.DATA.glob('*.json'):
            record=json.loads(meta.read_text())
            self.assertTrue(record['source_url'].startswith('https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/'))
            self.assertEqual(record['nodata'],'nan')
            self.assertEqual(record['center_col_row'],[[record['cols']*i//6,record['rows']*j//6]
                             for j in range(1,6) for i in range(1,6)])

    def test_bad_inputs_and_data(self):
        for site,tile in [('site01',1),('Site01',1.1),('Site04',26),('Site20',0)]:
            with self.assertRaises(ValueError):
                lunar.terrain(site,tile)
        with self.assertRaises(ValueError):
            lunar_geotiff.raster(b'<html>404</html>')
        with tempfile.TemporaryDirectory() as temp:
            dst=Path(temp)
            (dst/'Site01.json').write_bytes((lunar.DATA/'Site01.json').read_bytes())
            (dst/'Site01.f32').write_bytes(b'corrupt')
            with patch.object(lunar,'DATA',dst),self.assertRaises(ValueError):
                lunar.terrain('Site01',1)
            (dst/'Site01_final_adj_5mpp_surf.tif').write_bytes(b'corrupt')
            with self.assertRaises(ValueError):
                lunar_geotiff.download('Site01',dst)

    def test_strips(self):
        # Minimal synthetic IFD for an independent test of the binary parser.
        width=height=120
        data=bytearray(8192)
        data[:8]=struct.pack('<2sHI', b'II', 42, 8)
        tags={256:(3,[width]),257:(3,[height]),258:(3,[32]),259:(3,[1]),
              277:(3,[1]),278:(3,[1]),339:(3,[3]),279:(3,[4*width]*height),
              273:(4,[len(data)+4*width*k for k in range(height)]),
              33550:(12,[5,5,0]),33922:(12,[0,0,0,0,0,0]),
              34735:(3,[1,1,0,0]),34736:(12,[0]),34737:(2,b'Moon\x00')}
        struct.pack_into('<H',data,8,len(tags))
        offset=1024
        for k,(key,(typeid,items)) in enumerate(sorted(tags.items())):
            i=10+12*k
            fmt='<'+str(len(items))+{2:'s',3:'H',4:'I',12:'d'}[typeid]
            raw=struct.pack(fmt,items) if typeid==2 else struct.pack(fmt,*items)
            struct.pack_into('<HHII',data,i,key,typeid,len(items),offset)
            if len(raw)<=4:
                data[i+8:i+12]=raw.ljust(4,b'\x00')
            else:
                data[offset:offset+len(raw)]=raw
                offset+=len(raw)
        z=np.arange(width*height,dtype='<f4').reshape(height,width)
        data.extend(z.tobytes())
        meta,raw=lunar_geotiff.raster(data)
        self.assertEqual(hashlib.sha256(raw).hexdigest(),meta['windows_sha256'])
        for (i,j),z0 in zip(meta['center_col_row'],np.frombuffer(raw,'<f4').reshape(25,11,13)):
            np.testing.assert_array_equal(z0,z[j-5:j+6,i-6:i+7])


if __name__ == '__main__':
    unittest.main()
