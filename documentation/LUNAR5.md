# What the lunar grid measures

**Only 1,304 of 14,300 native cells in the archived windows contain a LOLA return.** The other 12,996 cells carry interpolated elevations. A zero spot count does not mean zero elevation. The median of the published per-cell RMS height uncertainties across those windows is 0.435 m. These maps support experiments on regional gradients and route feasibility. They cannot resolve a 0.14 m wheel or verify rock clearance.

![The first two maps show the source elevations and RMS uncertainty on Connecting ridge, with observed cells marked. The third shows the interpolated slope field.](../data/lunar/Site01-13.png)

## Reproduce the example

From the project root, the following commands use only the archived source windows. MATLAB needs a JVM for the SHA-256 digest. The raster calculations use base MATLAB. The equivalent Python implementation needs Python 3 and NumPy. Matplotlib is optional for figure regeneration.

```matlab
setupSelene();
[m, hidden] = v5.lunarTerrain(struct('site','Site01','tile',13,'seed',901));
disp(m.centerLatLon)
v5.lunarPlot('Site01',13)
testLunar()
```

```sh
python3 -c "from tools.lunar import terrain; print(terrain('Site01',13)['centerLatLon'])"
python3 -m unittest discover -s tests -p 'testLunar*.py' -v
python3 tools/lunar_figure.py
python3 tools/lunar_stats.py
```

Site01 window 13 is the comparatively gentle development example. Its mean fitted slope over the navigation grid is 5.79°. Site01 window 1 has a mean of 20.52° and a blocked start. The site and window identifiers remain fixed across methods, including failures.

## Acquisition and data rights

Source products are Michael K. Barker and colleagues’ [NASA Goddard PGDA product 78](https://pgda.gsfc.nasa.gov/products/78) from the Lunar Reconnaissance Orbiter Lunar Orbiter Laser Altimeter. See the [file index](https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/), [product readme](https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/README) and [Barker et al., 2021](https://doi.org/10.1016/j.pss.2020.105119). Adjusted laser tracks underpin the gridded surface. The authors describe the high interpolation fraction and model the uncertainty of the elevation product. [NASA identifies Leibnitz Beta as Mons Mouton](https://science.nasa.gov/svs/mons-mouton-a-newly-named-lunar-mountain/).

The table counts native cells within the full buffered source windows. RMS columns summarize the NASA uncertainty layer in metres. Empty spots still contribute to that layer. The first two regions support development. The other two are reserved for geographic evaluation. Data integrity checks cover all four. Neither spot counts nor error maps enter the controller.

| NASA site | Region | Role | Occupied / 3,575 cells | Spots | Median RMS | Max RMS |
|---|---|---|---:|---:|---:|---:|
| [Site01](../data/lunar/Site01.json) | Connecting ridge | Development | 334 | 349 | 0.372 | 1.329 |
| [Site04](../data/lunar/Site04.json) | Shackleton rim | Development | 324 | 337 | 0.379 | 1.949 |
| [Site20](../data/lunar/Site20.json) | Leibnitz Beta plateau, Mons Mouton | Geographic evaluation | 251 | 264 | 0.581 | 1.384 |
| [Site23](../data/lunar/Site23.json) | Malapert massif | Geographic evaluation | 395 | 419 | 0.456 | 1.526 |

[Paired source manifests](../data/lunar/) give the exact URL, filename, retrieval date, last-modified header, full-file SHA-256, extracted-byte SHA-256, GeoTIFF tags and native window centres. Retrieval on 28 December 2026 covered three rasters at each of four sites. Archive timestamps refer to file updates. The rasters combine multiple passes and provide no per-cell acquisition time. Individual shot dates would require the separate laser point tables.

NASA’s [science data policy](https://science.data.nasa.gov/about/license) applies CC0 to NASA-led mission data without a more restrictive notice. No such notice was found on these products. Retain attribution to NASA GSFC, LRO/LOLA and Barker et al. The project makes no claim of NASA affiliation or endorsement. No software redistribution licence is chosen here.

## Check against the original GeoTIFFs

The 12 original GeoTIFFs total 580,587,426 bytes. A network-enabled retrieval read them, extracted the windows and computed SHA-256 digests. The local copy preserves the 171,600 original sample bytes without rounding. Full GeoTIFFs stay outside Git. A local repeat requires access to the NASA host. The downloader retains originals under the ignored results folder, checks the pinned file digest before parsing, then byte-compares the extracted crops. A changed upstream file stops the run.

```sh
python3 tools/lunar_geotiff.py --site Site01 --product surf
python3 tools/lunar_geotiff.py
python3 tools/lunar_geotiff.py --rebuild
```

The last command restores the same byte-verified windows. The decoder accepts the exact little-endian, single-band, float32, uncompressed strip format of these pinned files. For independent verification, MATLAB's `v5.lunarImport('Site01')` uses the native Tiff reader and compares all 25 elevation windows. The Python extraction function and offline checks ran. The additional MATLAB download was interrupted before the full-file comparison completed. Local MATLAB checks passed for the archived windows. A fresh full-source comparison remains open.

## Coordinates and resolution

The frame is MOON_ME, JPL DE421, south polar stereographic with radius 1,737,400 m, central meridian 0°, scale 1 and zero false offsets. Grid x and y follow the projection axes. Near the pole these axes need not point along local geographic east and north. Distances use projected metres with the small local stereographic scale distortion retained.

1. Choose zero-based source column and row as the floored fractions 1/6 through 5/6 of raster width and height. Enumerate west to east across each projected row, then down the image. No window selection uses path success.
2. For source column c and row r, find the pixel centre at X = X₀ + 5(c + 0.5), Y = Y₀ − 5(r + 0.5). The GeoTIFF tie point identifies the outer corner. Latitude is 2 atan(hypot(X,Y)/(2R)) − π/2 and east longitude is atan2(X,Y). For Site01 window 13 the centre is (−10997.5, −12002.5) m or (−89.463158°, −137.501985°).
3. Store 25 × 11 × 13 little-endian float32 values per product. In each window the first row has the largest projected Y and the first column has the smallest X. Reverse the row order at import. The files without suffix contain elevation in metres, `-counts` contains spots per cell and `-rms` contains published RMS height errors in metres. Never resample counts as elevation.
4. A native 3 × 3 plane fit uses 5 m spacing over 10 m centre-to-centre spans. Derive roughness from the RMS of all nine height residuals. Bilinearly sample elevation, fitted derivatives and roughness onto the inner 37 × 25 node grid spanning 36 × 24 projected metres. The map centre corresponds to planner coordinate (18,12). Compute unit normals from (−gx,−gy,1) and slope from atan(hypot(gx,gy)). No additional measured detail is introduced.
5. Keep missing native values intact. A nonfinite interpolation neighbourhood excludes the affected planning cells. The planner sees finite placeholders only in cells already masked as missing. Quality layers remain on their native lattice. RMS uncertainty and local roughness describe different quantities. Spatial correlation precludes treating adjacent errors as independent wheel disturbances.

## Engineering assumptions

A gradient of 8° or residual RMS of 0.4 m raises a caution. At 15° or 1 m RMS the cell is excluded. These are conservative simulation choices for studying feasibility, without regolith calibration. Hazard codes are 0 open, 1 caution, 2 excluded by terrain, 3 missing and 4 artificial map edge. Start and goal are (2,12) and (34,12). An infeasible start must be handled before motion.

The dimensionless planning penalty is 1.5 times gradient magnitude plus 0.7 times roughness in metres, plus 3 when any of the surrounding nine cells is blocked. Open-cell traversability is its reciprocal after adding one. Blocked cells have zero traversability. The legacy energy model charges an additional 8 times the penalty in newtons plus 9 times uphill rise per metre. These weights are inherited or explicitly selected proxies. They do not measure lunar rolling resistance.

The MATLAB terrain adaptor also supplies idealized landmarks, a seeded traction field, an optional slip patch, barrier panels and a wall for fault injection. They are artificial. No measured rock locations are supplied. All inference and safety conclusions are conditional on sensor, obstacle and dynamics assumptions. See the [planner comparison](PLANNERS5.md) for an isolated experiment that holds this terrain model fixed.
