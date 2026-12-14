# USGS field benchmark
Sources: https://doi.org/10.5066/P14FFHW5 (CC0; July 18 2023 noon collection) and https://doi.org/10.5066/P19TLXVG (Marsh Island; March 11 2025). The release metadata confirms field spectrometer readings and GPS checkpoints respectively. The actual downloadable files could not be accessed in the development environment. No real measurements or field results are bundled.

## Spectral pairing protocol
Use calibrated reflectance products, not raw digital numbers. Match a common target, acquisition session and spectral response; integrate reference spectra over the camera band response. Keep calibration targets separate from held-out validation targets. Record uncertainty from calibration and spatial variability; do not invent missing uncertainty. Use fraction or percent consistently.

## Geo pairing protocol
Use independent GPS checkpoints, not ground control points used to fit the model. Compare terrain elevations only where the surface type matches. Transform horizontal and vertical datums explicitly; reject unknown CRS or elevation units. Sample the matching elevation raster and retain nodata exclusions. Use documented measurement uncertainties, not arbitrary constants.

## Running paired results
Prepare a CSV with pair_id,site,session,measurement,reference,measurement_sigma,reference_sigma,unit and optional correlation,bias_bound. Preserve raw-source checksums, pairing decisions and exclusions separately. The generic paired CSV interface is implemented; native raw raster/spectral adapters are not yet validated.
```sh
python fieldbench.py pairs.csv --unit m --tolerance 0.1 --output report.json
```
The tolerance above is illustrative, not a USGS specification. The engine reports bias, MAE, RMSE, decision counts, group count and input hash. Independent truth labels are required before estimating false acceptance/rejection. Single-session data cannot demonstrate cross-site generalization.
