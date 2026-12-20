# Design decisions

The decisions so far, taken from the code and `src/blueprint.yaml`. Lengths are in mm, angles in rad, times in s.

## Architecture

- **One library, two front ends.** `deflectometryCore` (static, C++23) holds all the logic.
  - `deflectometryGui` is a Qt main window on top of itom's AddInManager. It uses no Python and is not an itom plugin. itom supplies the real camera plugins.
  - `deflectometryCli` needs neither Qt nor itom.
- **One YAML file is one experiment.**
  - `Deflectometry(YAML::Node)` builds every object from it, and `exportTo()` writes back exactly what was read.
  - Missing or invalid keys throw `YAML::RepresentationException` with the position in the file. Unknown keys are ignored.
  - Doubles are written with `max_digits10` digits.
  - `test/yamlReadWriteTest` checks that no data is lost on a save and that a second save is identical to the first.
- **Three node levels.**
  - Directly under `camera` and `display`: settings made on the device.
  - `simulated`: physical properties that a real device has, typed in by hand for a simulation.
  - `calibration`: calibration results, the same for simulated and real devices.
- **Blocking, UI-free run.**
  - `Deflectometry::run(Observer&)` blocks, reports progress through `Observer` and `ProgressScope`, and stops by throwing `Cancelled`.
  - The GUI calls it from a worker thread. In the CLI, Ctrl+C cancels it.
- **Frames.**
  - World: the display's frame (`Display.h`). The origin is the screen centre, +x points right, +y down, +z into the screen.
  - Camera: the OpenCV convention (X image right, Y image down, Z along the optical axis). The origin is the entrance pupil centre.
  - Mirror: X horizontal and parallel to the screen, Y down the slope toward the display, Z roughly up.
  - A pose is a location plus a direction (`CoordinateTransform`), with roll 0.
- **Eigen 5 only through `LinearAlgebra.h`.** It is G+Smo's `gsEigen`, so matrices pass to G+Smo without copies. Images are OpenCV `cv::Mat`.
- **Every calibrated function is a `PolynomApprox`.** It stores normalized variables, a degree per variable, and the fit error.
- **Public/private split.**
  - The public code simulates measurements and reconstructs the mirror from given calibration data.
  - The private submodule `calibration-s-d` holds:
    - the calibration (`CameraFit`, `DisplayFit`);
    - Zernike reference mirrors;
    - the 7-step and dual phase measurements.
  - The CMake option `DEFLECTOMETRY_USE_CALIBRATION` compiles it into the core and defines `USE_CALIBRATION` for every target that uses the core.
  - goptical (GPLv3) is nested only in the private submodule, so the public build never links it.

## Submodules

| Submodule | Role | Build |
|---|---|---|
| `yaml-cpp` | configuration I/O | `add_subdirectory` |
| `cpp-logger` | logging | `add_subdirectory` |
| `gismo` | THB splines for the mirror surface | `ExternalProject`, shared library, built against our Eigen 5 |
| `itomProject` | GUI libraries, camera plugins | `ExternalProject` |
| `calibration-s-d` (private) | calibration; nests `goptical` for the simulated lens | sources compiled into `deflectometryCore` |

Outside the source tree: Eigen 5 (`EIGEN5_ROOT`), OpenCV, Qt, GoogleTest.

## Class hierarchy

```
Deflectometry                 orchestrator, owns all objects below
Noise                         seeded noise, seed 0 = off
Device                        resolution, pixelSize, bitDepth, calibrated flag
├── Display                   fringes into mContent, monitor settings, correcting functions
│   ├── DisplayReal           drives a real display
│   ├── DisplaySimulated      the display defects to simulate
│   └── DisplayFit<DisplayReal | DisplaySimulated>   (private) fits the correcting functions
└── Camera                    settings, the lens description from calibration, pose, correcting response
    ├── CameraReal            device id; captures from a real camera
    ├── CameraSimulated       reference mirror, signal level, response to simulate, lens prescription
    └── CameraFit<CameraReal | CameraSimulated>      (private) goptical lens; fits the description
Mirror                        pose; reflectLight(), reflectLocations()
├── MirrorThbs                THB height field: the reference (simulation) and the fitted mirror
└── MirrorZernike             (private) reference only
PhaseMeasure                  fringe sequence and decoding into a PhaseMap per camera position
├── PhaseMeasure3
├── PhaseMeasure7             (private)
└── PhaseMeasureDual          (private) two fringe frequencies
Observer, ProgressScope, Cancelled    progress and cancellation
CoordinateTransform           location and direction
PolynomApprox                 every calibrated function
```

## Intended operation

1. **Fixed settings.**
   - Focus and `fStop` stay fixed between calibration and measurement, because the camera's calibration polynomials are valid only for them.
   - The monitor's `contrast` and `brightness` stay fixed for the same reason.
2. **Calibration before every experiment**, with the private code.
   - It writes `camera/calibration` and `display/calibration`.
   - In simulation, the goptical lens and `display/simulated` stand in for the real devices.
3. **Acquisition**, for each of the 2 camera positions:
   - a black frame (`mActualBlackImages`), which is subtracted from the measurement images;
   - then the fringe sequence of the `PhaseMeasure`: `Display::renderFringes()`, then `Camera::capture()`.
4. **Decoding.**
   - Each frame is linearized with the camera's `transferFunction`.
   - Each camera position gives a `PhaseMap`: per pixel the screen point, the modulation and a validity flag.
   - The top band of the image (`directCalibrationViewBand`) sees the screen directly. It gives the camera pose of each run.
5. **Fit.** `MirrorThbs::fit()` runs Gauss–Newton over the THB heights.
   - Both camera positions are fitted together, which fixes the mirror's height.
   - Each pixel's ray starts at its entrance pupil point and passes through its conjugate point. It hits the current mirror estimate, reflects, and hits the screen surface (`surfaceDeviation`).
   - The residual is the distance from that hit to the decoded screen point.
   - The fit returns σ²(JᵀJ)⁻¹. The result goes to `mirror/fit`.
6. **Simulation** renders the images instead of capturing them.
   - It samples the entrance pupil inside the vignetting curves and jitters the conjugate point by `spread`.
   - The rays reflect off `mirror/reference` and read the display with its simulated defects.
   - Camera positions and ambient light come from the file.
   - Without the private code, the simulation renders and reconstructs with the given calibration nodes, so both nodes are required.

Signal paths, as in `Display.h` and `Camera.h` (the steps marked "sim" run only in simulation):

- **Display:** content → correcting `transferFunction` → quantize → simulated `transferFunction` (sim) → + `blackLevel` (sim) → × simulated `luminanceFalloff` (sim).
- **Camera, simulation:** pupil samples → + ambient → × cos⁴ → × `whiteElectronRate`·`exposure` (electrons) → shot noise → × 10^(`gain`/20)/`fullWell` → clip at 1 → simulated `transferFunction` → quantize.
- **Camera, real:** the output is normed into [0 : 1].
- **Camera, both:** correcting `transferFunction`, giving a linear signal.

## YAML nodes and members

| YAML node | Class::member | Reason |
|---|---|---|
| `simulation` | `Deflectometry::mSimulation` | One file format for both modes. It selects the simulated or the real camera and display. |
| `noise/seed` | `Noise::mSeed` | Reproducible noise; 0 turns it off. |
| `phaseMeasure/type` | `Deflectometry::mPhaseMeasure` | 3 is public. 7 and dual suppress the harmonics of a nonlinear response. |
| `phaseMeasure/dual` | `PhaseMeasureDual::mFrequencies`, `mPhaseShiftCounts` | Two fringe frequencies, for unwrapping the phase. |
| `cameraPositions` | `Deflectometry::mCameraPositions`, `MirrorThbs::mCameraPositions` | Simulation only. One calibrated camera at 2 positions forms the stereo pair. The location is the entrance pupil centre. Real runs will estimate the positions. |
| `ambientLight` | `Deflectometry::mAmbientLights` → `Camera::mAmbientLight` | Simulation only, one value per position, relative to display white. |
| `mirrorPosition` | `Mirror::mTransform2world` | Pose of the reference and the fitted mirror. Needed exactly at first, approximately later. |
| `mirror/reference/thbSpline` | `Deflectometry::mMirrorRef` (`MirrorThbs`), `CameraSimulated::mMirrorRef` | Simulation only: the true mirror. Real runs ignore it. |
| `mirror/reference/zernike` | `MirrorZernike` (private) | Analytic test surfaces, in the OSA/ANSI convention. |
| `mirror/fit` | `Deflectometry::mMirrorFit`: `MirrorThbs::mRadius`, `mValidRadius`, `mSurface` | The measured mirror: a cubic THB height field, C² everywhere. Rational THB was rejected. A spline in the input is rejected; the fit writes its result here. |
| `camera/resolution`, `pixelSize`, `bitDepth` | `Device::mWidth`, `mHeight`, `mPixelSize`, `mBitDepth` | Shared by camera and display. The bit depth is 1..16. |
| `camera/id` | `CameraReal::mId` | Selects the V4L2 device. |
| `camera/directCalibrationViewBand` | `Camera::mDirectCalibrationViewBand` | The top band sees the screen directly, which locates the camera in every run. |
| `camera/fStop` | `Camera::mFstop` | Fixed between calibration and measurement. |
| `camera/exposure`, `gain`, `fullWell` | `Camera::mExposure`, `mGain`, `mFullWell` | The simulation uses them for signal and shot noise. For real runs they are documentation. `fullWell` is the EMVA 1288 saturation capacity at 0 dB, a datasheet value. |
| `camera/simulated/whiteElectronRate` | `CameraSimulated::mWhiteElectronRate` | The signal level of display white seen via the mirror, typed in for simulation. |
| `camera/simulated/transferFunction` | `CameraSimulated::mSimulatedTransferFunction` | The camera response to simulate, so that the simulation can calibrate its correction. |
| `camera/simulated/lens`, `frontFromSensor`, `openFstop` | `CameraSimulated::mLensElements`, `mFrontFromSensor`, `mOpenFstop` → `CameraFit::mLens` | The true lens for simulated calibration. The stop radius is scaled by `openFstop`/`fStop`. The public code reads and writes them, so they survive a save. |
| `camera/calibration/transferFunction` | `Camera::mCorrectingTransferFunction` | Linearizes the frames. A camera nonlinearity acts after the per-pixel scaling and the ambient light, so the display's pre-compensation can't remove it. |
| `camera/calibration/vignetting/outer`, `inner` | `Camera::mVignettingOuter`, `mVignettingInner` | The shape of each pixel's bundle on the entrance pupil, for rendering. |
| `camera/calibration/entrancePupilX`, `Y` | `Camera::mEntrancePupilX`, `mEntrancePupilY` | Where the pixel's ray crosses the pupil plane. Real rays don't share one point. |
| `camera/calibration/conjugatePointX`, `Y`, `Z` | `Camera::mConjugatePointX`, `mConjugatePointY`, `mConjugatePointZ` | The point imaged sharply on the pixel, which sets the ray direction and the focus. A per-pixel ray model, not a pinhole with distortion. |
| `camera/calibration/spread/middle`, `longEdge` | `Camera::mSpreadMiddle`, `mSpreadLongEdge` | The PSF σ on the sensor, growing with r², for aberrations and diffraction. |
| (none) | `Camera::mTransform2world`, `mTransform2mirror` | The camera pose. Its origin is the entrance pupil centre, simulated or real. |
| `display/resolution`, `pixelSize`, `bitDepth` | `Device` members | As for the camera. |
| `display/contrast`, `brightness` | `Display::mContrast`, `mBrightness` | Monitor menu settings (DDC/CI). The calibration is valid only with them. Documentation only. |
| `display/simulated/blackLevel` | `DisplaySimulated::mBlackLevel` | 1 / contrast ratio of the panel, relative to white. |
| `display/simulated/surfaceDeviation`, `transferFunction`, `luminanceFalloff` | `DisplaySimulated::mSimulatedSurfaceDeviation`, `mSimulatedTransferFunction`, `mSimulatedLuminanceFalloff` | The display defects to simulate, so that the simulation can calibrate the corrections. |
| `display/calibration/surfaceDeviation` | `Display::mCorrectingSurfaceDeviation` | The screen isn't flat. Rays hit this surface, not the ideal plane. |
| `display/calibration/transferFunction` | `Display::mCorrectingTransferFunction` | Gamma pre-compensation of the fringes, to suppress their harmonics. |
| `display/calibration/luminanceFalloff` | `Display::mCorrectingLuminanceFalloff` | Kept for completeness. The phase doesn't depend on it. |
| (none) | `Deflectometry::mActualBlackImages` | A black frame per position, subtracted from each image. |
| `*/calibration/date` | (none) | Not read, so not written back. |
