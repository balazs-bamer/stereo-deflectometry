# Design decisions

The decisions so far and the reasons behind them, collected from the code, `src/blueprint.yaml` and the design discussions. Lengths are in mm, angles in rad, times in s. This file says what is calibrated and why. How it is calibrated belongs to the private `calibration-s-d` submodule.

Capture, decoding and the fit are still TODOs in the code. Where this file describes them, it describes the plan.

## Goal and measurement principle

- **Goal: metrology-grade measurement of freeform mirrors.**
  - Targets: slope errors of a few µrad, height errors below 1 µm.
  - Every result comes with its uncertainty. A surface map alone doesn't tell a buyer whether a part is within tolerance; a map with a trustworthy uncertainty does.
- **Phase-measuring stereo deflectometry.**
  - The screen shows phase-shifted cosine fringes. Decoding them in a camera pixel gives the screen point that the pixel sees via the mirror.
  - The mirror normal at the hit point is the bisector of the directions toward the camera and toward that screen point.
  - Where the camera ray hits the mirror is unknown. A different height with a different slope explains the same pixel: the height–slope ambiguity.
  - A second camera position resolves it. Both views must see the same surface, and their normals agree only at the true height.
- **Phase shifting, not coded features such as dots, lines or De Bruijn patterns.**
  - The screen is out of focus, and a curved mirror stretches and shears its image. A blurred, distorted dot or edge moves by an amount that depends on the shape being measured. A blurred sinusoid only loses contrast; its phase stays.
  - It gives a correspondence at every pixel, not only at the features.
  - Brightness and contrast variations cancel in the phase: vignetting, the mirror's reflectance, the LCD's angle-dependent brightness.
  - Only a nonlinear response hurts. It adds harmonics to the fringes, and N-step phase shifting is blind only to harmonics up to order N−2.
  - Coded patterns stay useful for unwrapping (Gray code) and as an independent cross-check.
- **Focus on the mirror.**
  - Each pixel should see one small mirror patch. Focused on the reflection, a pixel averages the slopes over a larger patch: small defects and the mirror's edge smear, and a varying curvature biases the average.
  - Focused on the mirror, a pixel's light cone meets it in one point with one normal, so the blur on the screen is the same for every test piece (see Moiré). Focused farther, the curvature spreads the mirror patch on the screen by about 2L/R, R the radius of curvature: for a strongly curved piece, the fringes would lose their contrast.
  - Focus and f-stop are set once for the setup, not for each test piece.
  - Blur on the screen side only lowers the fringe contrast. It also suppresses moiré between screen and camera pixels.
  - A curved mirror has no single image plane of the screen anyway: its virtual image lies at different distances, and is astigmatic on a freeform.
  - The aperture sets the balance. Stopping down keeps fringe contrast and depth of field over a deep mirror, but costs light and adds diffraction.
- **Moiré.**
  - A pixel's footprint on the screen is about D·L/u wide: pupil diameter D, mirror–screen distance L, camera–mirror distance u.
  - It should cover at least 3 screen pixels, and the fringe period should be much larger than the footprint.
  - With a footprint of 1–2 screen pixels, moiré shifts the footprint's centroid. That gives a phase ripple of up to tens of mrad.

## Architecture

- **One library, two front ends.** `deflectometryCore` (static, C++23) holds all the logic. It depends on neither Qt nor itom, so the simulation, the CLI and the tests run without them.
  - `deflectometryGui` is a Qt main window on top of itom's AddInManager. It uses no Python and is not an itom plugin; an earlier plan of an itom filter plugin driven from Python was dropped. itom supplies the real camera plugins.
  - `deflectometryCli` needs neither Qt nor itom.
- **One YAML file is one experiment.**
  - A calibration is valid only with the settings it was made with, so settings, calibration and results belong in one file. Running a file again repeats the experiment.
  - `Deflectometry(YAML::Node)` builds every object from it, and `exportTo()` writes back exactly what was read.
  - Missing or invalid keys throw `YAML::RepresentationException` with the position in the file. Unknown keys are ignored. A renamed key makes old files fail loudly, because the new key is missing.
  - Doubles are written with `max_digits10` digits, which round-trips exactly. G+Smo's own XML writes 16 digits, which doesn't; this is one reason the THB spline is stored in the YAML too.
  - `test/yamlReadWriteTest` checks that no data is lost on a save and that a second save is identical to the first.
- **Three node levels.**
  - Directly under `camera` and `display`: settings made on the device.
  - `simulated`: physical properties that a real device has, typed in by hand for a simulation. This is the truth.
  - `calibration`: calibration results, the same for simulated and real devices. This is what the reconstruction assumes.
  - Keeping the truth apart from the assumption lets a simulation calibrate itself. It then shows how calibration errors turn into surface errors.
- **Blocking, UI-free run.**
  - `Deflectometry::run(Observer&)` blocks, reports progress through `Observer` and `ProgressScope`, and stops by throwing `Cancelled`.
  - The GUI calls it from a worker thread. In the CLI, Ctrl+C cancels it.
  - The measurement never runs in the GUI thread. Widgets, the full-screen pattern window included, live there, and blocking calls into them from the GUI thread would deadlock. So library calls stay blocking and thread-agnostic, and all Qt marshalling stays in the front ends.
  - Pitfall: once the worker drives the display through blocking calls into the GUI thread, the GUI must keep processing events while it waits for the worker to stop.
  - Planned: cancellation checked per pattern, per fit iteration and per block of rendered rows, and RAII guards that blank the display and stop the cameras on cancel or error.
- **Parallel loops on one `ThreadPool`** (`util/ThreadPool.h`), owned by `Deflectometry`, with the top-level `threads`.
  - The objects that run loops get it by reference, `CameraSimulated` in its constructor. So one set of workers serves the whole process, and it waits between loops instead of being started again.
  - A loop is a body and a chunk size. The workers and the calling thread take chunks one at a time from an atomic counter, so cheap chunks (pixels that miss the mirror) and expensive ones (Newton iterations, vignetted bundles) balance out. `PerThread` holds scratch memory per thread, a cache line apart.
  - Results don't depend on the thread count. Chunk boundaries depend only on the chunk size, each chunk seeds its own random generator, and partial sums are kept per chunk and added up in chunk order. So one thread and many give bit-identical images and fits, and tests can run on one thread.
  - Progress and cancellation as in `run()`. Every thread checks for cancellation before each chunk. Only the calling thread reports progress, so it never goes back. The first exception, `Cancelled` included, stops the loop and comes back to the caller.
  - One loop at a time. A nested loop, or one from a second thread, runs serially in its own thread. So nesting can't deadlock, and the aiming preview doesn't wait for a running fit.
  - The code the chunks call must be thread safe. `PolynomApprox::eval()` keeps its scratch memory `thread_local`.
  - Evaluating a finished THB spline only reads. `test/thbSplineThreadsTest` evaluates a three-level spline from the pool: the surface with its derivatives, and the basis with its active functions and the level at a point. ThreadSanitizer reports nothing inside G+Smo or Eigen.
  - The one hazard is `gsHTensorBasis::needLevel()`. A call that names a level the basis lacks, such as `tensorLevel()`, `numKnots()` or `knot()`, adds it to the `mutable` `m_bases`, and two threads doing so race (a probe got 26 reports). So parallel code asks only for levels up to `maxLevel()`, which construction and refinement create. Refining is never parallel.
  - `-DDEFLECTOMETRY_SANITIZER=thread` instruments every target and G+Smo, in a build directory of its own. A race then fails the test with exit code 66. itom, Qt, OpenCV and GoogleTest stay uninstrumented, so the GUI isn't checked this way.
  - Rejected:
    - a fixed range per thread: it balances badly, and passes on neither exceptions nor progress;
    - oneTBB: its default partitioner chooses chunk boundaries at run time, and it would be a new dependency for the public build;
    - OpenMP: exceptions must not leave a parallel region, idle threads spin, and G+Smo is built without it;
    - `std::execution::par`: no control over chunks or cancellation;
    - Qt's thread pool: it would put Qt into the core library;
    - a pool of the simulated camera's own: the fit and the decoding need threads in real runs too, where there is no simulated camera, and two pools would run more threads than cores.
- **Frames.**
  - World: the display's frame (`Display.h`). The origin is the screen centre, +x points right, +y down, +z into the screen. The screen is the one rigid object that every measurement refers to.
  - Camera: the OpenCV convention (X image right, Y image down, Z along the optical axis). The origin is the entrance pupil centre, simulated or real, calibrated or not.
    - It is the lens's projection centre. OpenCV's calibration returns it, and it can be found optically, as the no-parallax point. The sensor and the lens vertices can't be seen in the images.
    - Rejected: the sensor centre, which needs a mechanical measurement and would make the builds with and without the lens model disagree by the pupil–sensor distance.
    - Rejected: a point on the focus surface. Most of the scene would lie behind the camera, the location would move by hundreds of mm on refocusing, and its depth is the least precise calibrated quantity.
  - Mirror: X horizontal and parallel to the screen, Y down the slope toward the display, Z roughly up.
  - A pose is a location plus a direction (`CoordinateTransform`), with roll 0.
- **Eigen 5 only through `LinearAlgebra.h`.** It is G+Smo's `gsEigen`, so matrices pass to G+Smo without copies. Images are OpenCV `cv::Mat`.
  - Ray batches are `Matrix3Xd`, one ray per column, the layout G+Smo's `eval_into` takes.
  - A benchmark gave three rules. Per-ray loops are 3–7× faster than Eigen expressions over the whole batch. The memory layout makes no difference once memory bandwidth limits. `-march=native` doubled the time on the development machine's Ivy Bridge CPU, so it isn't used.
  - A row-major 3×N matrix (struct of arrays) is the fallback if vector math ever dominates. The THB evaluation costs far more.
- **Every calibrated function is a `PolynomApprox`.** It stores normalized variables, a degree per variable, and the fit error, so the accuracy travels with the data.
  - Its gradient is exact, not a finite difference: `evalWithGradient()` evaluates derivative coefficients that the fit, the YAML constructor and `constant()` derive from the coefficients. They are never written, so the file stays as it was and can't contradict them.
- **Own ray tracer in double precision, not Blender or Mitsuba.**
  - It intersects the THB surface directly, by Newton's method along the ray. The ground truth is then the surface itself. A renderer needs a triangle mesh whose interpolated normals don't belong to its flat faces.
  - Renderers work in single precision. Their tone mapping, denoising and pixel filters bias the phase. Their thin-lens camera has no real entrance pupil, distortion or pupil aberration.
  - Pupil sampling uses the same sample positions in every phase step. The render is then a fixed quadrature rule, and its sampling error doesn't enter the phase. Noise comes only from our own model.
- **Public/private split.**
  - The public code simulates measurements and reconstructs the mirror from given calibration data: the framework and the synthetic end-to-end validation. Its calibration nodes are a documented interface, so anyone with a calibration of their own can fill them.
  - The private submodule `calibration-s-d` holds:
    - the calibration (`CameraFit`, `DisplayFit`) and its procedures;
    - Zernike reference mirrors;
    - the 7-step and dual phase measurements.
  - Why: the calibration is the know-how. What the system measures, and how well, can be shown without revealing it. Calibrated data can be published, because a program's output isn't covered by its licence.
  - The CMake option `DEFLECTOMETRY_USE_CALIBRATION` compiles the submodule into the core and defines `USE_CALIBRATION` for every target that uses the core.
  - goptical (GPLv3) is nested only in the private submodule, so the public build never links it. Only a simulated camera needs it, as its true lens; a real camera works from its calibrated rays. The public code (AGPLv3) then contains only the project's own code and permissively or weakly licensed libraries.

## Submodules

| Submodule | Role | Build | Reason |
| --- | --- | --- | --- |
| `yaml-cpp` | configuration I/O | `add_subdirectory` | Readable files with comments, exact double round trip, error positions. |
| `cpp-logger` | logging | `add_subdirectory` | |
| `gismo` | THB splines for the mirror surface | `ExternalProject`, shared library, built against our Eigen 5 | Local refinement, C² cubic bases, and fitting parts to reuse: basis evaluation, refinement marking, the thin-plate matrix. MPL-2.0. Built against our Eigen, so matrices pass without copies. |
| `itomProject` | GUI libraries, camera plugins | `ExternalProject` | Camera plugins with one interface. itom's plugins link against freshly built itom libraries only when itom is the top-level CMake project. Its LGPL exception covers classes derived from its own. |
| `calibration-s-d` (private) | calibration; nests `goptical` for the simulated lens | sources compiled into `deflectometryCore` | Keeps the know-how and the GPLv3 code out of the public build. |

Outside the source tree: Eigen 5 (`EIGEN5_ROOT`), OpenCV, Qt, GoogleTest.

## Class hierarchy

```
Deflectometry                 orchestrator, owns all objects below
Noise                         seeded noise, seed 0 = off
Device                        resolution, pixelSize, bitDepth, wavelength, calibrated flag and date
├── Display                   fringes into mContent, monitor settings, correcting functions
│   ├── DisplayReal           drives a real display
│   ├── DisplaySimulated      the display defects to simulate; screen hits and luminances for rendering
│   └── DisplayFit<DisplayReal | DisplaySimulated>   (private) fits the correcting functions
└── Camera                    settings, the lens description from calibration, pose, correcting response
    ├── CameraReal            device id; captures from a real camera
    ├── CameraSimulated       renders via the reference mirror, the hit cache, signal level, response to simulate, lens prescription
    └── CameraFit<CameraReal | CameraSimulated>      (private) goptical lens; fits the description
Mirror                        pose; reflectLight(), reflectLocations(): the tracing, once for every surface
├── MirrorThbs                THB height field: the reference (simulation) and the fitted mirror
└── MirrorZernike             (private) reference only
PhaseMeasure                  fringe sequence and decoding into a PhaseMap per camera position
├── PhaseMeasure3
├── PhaseMeasure7             (private)
└── PhaseMeasureDual          (private) two fringe frequencies
Observer, ProgressScope, Cancelled    progress and cancellation
ThreadPool, PerThread         parallel loops in chunks, scratch memory per thread
CoordinateTransform           location and direction
PolynomApprox                 every calibrated function
```

- **Real, simulated, fit.** The simulated class holds the truth to render with, the real class drives the hardware, and the private fit class calibrates either one. All three share the base class's `calibration` node.
- **`CameraFit<tCamera>`** derives from the camera it calibrates. Its constructors are constrained, so a simulated camera must get a reference mirror and a real camera can't take one.
- **The reference mirror lives only in `CameraSimulated`** (`mMirrorRef`). A real camera sees the real mirror.
- **`MirrorThbs` is both the reference and the fit**, so a simulation compares them directly, and a fit can be fed back as a reference.
- **`PhaseMeasure` pairs the fringe generator with its decoder**, so the two can't disagree.

## Intended operation

1. **Fixed settings.**
   - Focus and `fStop` stay fixed between calibration and measurement, because the camera's calibration polynomials are valid only for them. Both move the rays by far more than the µrad budget:
     - refocusing by 0.01 mm of lens travel turns the rays at the image edge by 66–84 µrad, and moves the entrance pupil;
     - the f-number moves where a pixel's ray crosses the pupil plane. For the test lens, at the image edge, that crossing sits 16 µm off centre at f/8 and 256 µm at f/3.45. The ray pivots about the point in focus, so with the focus on the mirror at 514 mm, 1 µm there tilts it by 1.95 µrad;
     - a focus variable in the polynomials was rejected, because the rays would need the lens position to 0.15 µm.
   - The monitor's `contrast` and `brightness` stay fixed for the same reason: the display's transfer function and black level belong to them.
     - Content-dependent features are off: dynamic contrast, local dimming, eco mode, the ambient light sensor. They would change the backlight between patterns.
     - The monitor's gamma stays at its default; the calibrated transfer function handles it.
   - The display warms up for 30–60 min. Its luminance drifts meanwhile, and thermal expansion moves the pixels by µm.
   - Flicker between phase steps must stay below 0.1 % of the frame mean, checked at the brightness and exposure actually used.
     - Backlight PWM is the usual cause.
     - Not seeing artifacts proves nothing. A global-shutter camera shows PWM only as the whole frame getting brighter or darker from one frame to the next, and 0.1 % is far below what the eye notices.
   - The display runs at a brightness that passes the check. Full brightness is the fallback, because many backlights use PWM only below it.
   - The exposure defaults to whole display refresh periods: 0.05 s is 3 periods at 60 Hz. A backlight modulated in step with the frame rate then gives every frame the same light.
   - Temporal dithering (FRC) is minor. It exists only on panels that dither, it moves single pixels by ±1 code in an alternating pattern, and a camera pixel averages several screen pixels.
   - The camera gain stays at 0 dB. Gain adds no photons: the signal-to-noise ratio is set by the shot noise. If white saturates, the exposure gets shorter, as far as the flicker check allows, or the lens gets an ND filter; the display settings never change for that.
   - The room lights are off and the surroundings matte black.
2. **Calibration before every experiment**, with the private code.
   - It writes `camera/calibration` and `display/calibration`.
   - Accuracy needed:
     - the pixels' rays: µrad, so their pupil crossings to about 0.5 µm;
     - the focus depth: only about a tenth of the depth of field. An error there slides the conjugate point along its own ray, so it only changes the bundle's width, by the same fraction of the in-focus blur at any f-stop;
     - the bundle shape (vignetting, spread): only 5–10 %, since it affects only the contrast and a small phase bias.
   - In simulation, the goptical lens and `display/simulated` stand in for the real devices.
3. **Acquisition**, for each of the 2 camera positions:
   - a black frame (`mActualBlackImages`), subtracted pixel by pixel from the measurement images. It removes the sensor offset, the ambient light and the display's black level. The black level depends on the viewing angle, so it differs per pixel and a scalar won't do;
   - then the fringe sequence of the `PhaseMeasure`: `Display::renderFringes()`, then `Camera::capture()`.
   - A pattern counts as shown only once it is stable on the panel: after the buffer swap, the monitor's input lag and the liquid crystal's response. The capture waits `display/settleTime` after each pattern change.
4. **Decoding.**
   - Each frame is first linearized with the camera's `transferFunction`.
   - Each camera position gives a `PhaseMap`: per pixel the screen point, the modulation and a validity flag.
   - The phase is ambiguous modulo 2π; two fringe frequencies (`dual`) resolve it.
   - Validity tests the absolute modulation against the expected noise, not the relative contrast. Ambient light lowers the relative contrast without harming the phase.
   - Pixels that see the screen directly decode valid phases too. They are excluded from the reflection data, or they would look like mirror.
   - The top band of the image (`directCalibrationViewBand`) sees the screen directly. Decoding it gives dense pixel-to-screen correspondences, and from them the camera pose of each run:
     - the screen pose follows in each camera's frame, so the flat-mirror ambiguity of the next section doesn't arise;
     - the two positions' poses together give the stereo pose for free;
     - it checks for drift in every run, which a one-time calibration can't.
   - Limits of the direct view: the patch is small and oblique, so distance and rotation are weaker than the sideways position. The reflections land on other parts of the screen, so small rotation errors grow with the distance. The patch is out of focus, and the LCD's gamma changes with the viewing angle.
5. **Fit.** `MirrorThbs::fit()` runs Gauss–Newton over the THB heights, see [Mirror surface and fit](#mirror-surface-and-fit).
   - Both camera positions are fitted together, which fixes the mirror's height.
   - Each pixel's ray starts at its entrance pupil point and passes through its conjugate point. It hits the current mirror estimate, reflects, and hits the screen surface (`surfaceDeviation`).
   - The residual is the distance from that hit to the decoded screen point.
   - The fit returns σ²(JᵀJ)⁻¹. The result goes to `mirror/fit`.
6. **Simulation** renders the images instead of capturing them, see [Simulation](#simulation).
   - It samples the entrance pupil inside the vignetting curves and jitters the conjugate point by `spread`.
   - The rays reflect off `mirror/reference` and read the display with its simulated defects.
   - Camera positions and ambient light come from the file.
   - Without the private code, the simulation renders and reconstructs with the given calibration nodes, so both nodes are required.

Signal paths, as in `Display.h` and `Camera.h` (the steps marked "sim" run only in simulation):

- **Display:** content → correcting `transferFunction` → quantize → simulated `transferFunction` (sim) → + `blackLevel` (sim) → × simulated `luminanceFalloff` (sim).
- **Camera, simulation:** pupil samples → + ambient → × cos⁴ → × π/4·`whiteLuminance`·`lensTransmission`/`fStop`²·`responsivity`·`exposure` (electrons) → shot noise → × 10^(`gain`/20)/`fullWell` → clip at 1 → simulated `transferFunction` → quantize.
- **Range check, simulation:** on the optical axis, display white plus each ambient light must stay below 0.95 of full scale, which leaves room for the shot noise, and the fringes from display black to white must span at least 0.3. Otherwise the file is rejected when it is read (`Deflectometry::csSignalPeakMax`, `csSignalSwingMin`).
- **Camera, real:** the output is normed into [0 : 1].
- **Camera, both:** correcting `transferFunction`, giving a linear signal.
- **Why two correcting transfer functions.** The display's nonlinearity acts before the per-pixel scaling (vignetting, cos⁴, mirror reflectance) and before the ambient light is added; the camera's acts after. One display pre-compensation is right for every pixel only if the camera is linear. A nonlinear camera would also bend the display's transfer function, which is measured through the camera.
- **Why the lens isn't corrected.** Geometric lens defects (distortion, pupil aberration, field curvature, sensor tilt) are part of each pixel's calibrated ray, so they cause no error, and undistorting the images would only resample them. Intensity defects that are the same in every phase step (vignetting, cos⁴, pixel sensitivity, dark offset) cancel in the phase and cost only contrast.

## Mirror surface and fit

- **A cubic THB height field z = f(x, y)** in the mirror frame (`gsTHBSpline<2>`, one coefficient per basis function).
  - Height field: one unknown per basis function, and the slope equations are linear in the coefficients. A parametric surface also lets control points slide along the surface, which the measurement can't see. A mirror never folds over, so nothing is lost.
  - The normal (−f_x, −f_y, 1) is exact for any slope, and mirrors are nearly flat in slope terms: a 200 mm f/5 paraboloid has 2.9° at its edge.
  - Cubic with single knots: C² everywhere, also across refinement levels, so the curvature and the thin-plate energy are continuous. Slopes alone would need only C¹.
  - THB: refinement stays local, where the residual needs it.
  - Rational THB was rejected. Its weights enter nonlinearly, scaling all of them changes nothing, so the Jacobian is rank-deficient, and G+Smo's implementation is immature. Exact conics don't help with a real mirror. A known nominal conic would become an analytic base plus a THB deviation.
  - One representation inside the loop. The forward trace needs the very surface the fit adjusts, so there is no Zernike-plus-residual split. Zernike terms are for references and diagnostics only: their global support can't follow local defects.
- **Pipeline for an unknown surface.**
  1. Stereo point search, with no surface model. Each pixel's ray is scanned over a depth range around `mirrorPosition`. At each depth, the normal required by one camera position is compared with the one required by the other position at the same point. The best depth wins. A coarse scan comes first, then refinement, since the mismatch can have several minima along the ray.
  2. Linear fit of value rows (the points) and slope rows (the normals), plus λK: (AᵀA + λK)·c = Aᵀs. It is one solve, and the points fix the height. Value rows (mm) and slope rows (rad) need deliberate weights.
  3. Ray-based Gauss–Newton or Levenberg–Marquardt on the screen residuals of both positions together, recomputing the hit points from the surface each time.
- **Why the ray-based fit is the final estimator**, rather than iterating the linear slope fit:
  - The slope fit holds the hit points fixed, so it contains no height information. Its iteration multiplies an error of wavelength Λ by about κ·Λ/(2πL) per step, with κ a geometry factor of order 1. A constant height error is never damped, and alternating the cameras doesn't change that.
  - The ray-based fit minimizes a real objective, which LM decreases monotonically. Height is one of its unknowns, determined by all the data.
  - Its residuals are in screen mm, the units of the noise, so it is the maximum-likelihood estimate and gives the covariance.
- **Residuals on the screen, not in the image.** Tracing forward from a pixel's known ray takes one surface intersection, one reflection and one plane hit. Comparing in the image would need a search per screen point. Predicted and decoded points share the pixel index, so no inverse distortion is needed.
- **The backtrace ray** runs from the centroid of the visible pupil (`entrancePupilX/Y`) through the conjugate point.
  - It is exact to first order: the decoded point is the pupil-weighted mean of the bundle's screen hits, and the linear term averages out.
  - The ray through the pupil centre would be wrong to first order wherever vignetting moves the centroid.
  - The ray hitting the centre of the screen blur spot depends on the mirror, so it would need the whole bundle traced.
  - What remains is second order: about tan β·α²/8, with β the screen's tilt against the reflected ray and α the bundle's half-angle. That is 0.3 µrad at f/8 and 2.4 µrad at f/2.8 for a 16 mm lens. Defocus on a deep mirror adds a small term, largest at local features.
  - The simulation measures this floor: render with bundles, trace single rays through the true mirror, and compare. If the difference exceeds a tenth of the decoding noise, the prediction becomes the mean over 7–19 deterministic pupil samples. The Jacobian keeps its structure.
- **Jacobian.** A coefficient moves the hit point along the ray by ∂t/∂cⱼ = Tⱼ / (N·d), with N = (−f_x, −f_y, 1). The slope changes through ∇Tⱼ and, because the hit point moved, through the Hessian of f.
  - Each row touches only the 16 basis functions active at its hit point, so JᵀJ is sparse and a sparse Cholesky solves it.
  - The analytic Jacobian is checked against finite differences. Thanks to the locality, a finite-difference Jacobian costs about as much and is a sensible first version.
  - Grazing rays (N·d → 0) and rays that miss the surface or the screen are dropped for that step, or get a robust loss.
- **Uncertainty.**
  - Cov(c) ≈ σ²·(JᵀJ + λK)⁻¹, with weights JᵀWJ when the noise differs between rays. The height variance at (x, y) is T(x, y)ᵀ·Cov(c)·T(x, y), with T the vector of basis values there. Over a grid that is the uncertainty map.
  - Eigenvectors of JᵀJ with small eigenvalues are the surface changes the data barely sees: the overall height with a short baseline, the rim. The condition number compares setups in simulation before building one.
  - Random errors (phase noise) average out. Systematic ones (calibration) are smooth, low-order and invisible to repetition: a wrong distance gives false power, a screen tilt false astigmatism. Both are propagated, linearly (J·Σ·Jᵀ) or by Monte Carlo.
  - The curl of the measured slope field is a free quality indicator. Random curl means noise; structured curl means a systematic error; curl along a line means a real feature or an edge.
  - Results can also be reported as low-order terms (power, astigmatism, coma) with uncertainties, the way optical customers think.
- **Refinement.** Elements are marked where the residual is large, as in G+Smo's `gsHFitting`. The stopping tolerance comes from the slope noise level, or the refinement follows the noise. Basis functions with a tiny JᵀJ diagonal have no data, and refining there is pointless.
- **Circular aperture on a square domain.** Basis functions without data are dropped, and hits outside `radius` are rejected.
- **The fitting class** subclasses `gsFitting`, reusing the THB basis evaluation, `refineElements`, the refinement marking and the thin-plate matrix. `gsFitting` itself fits points at known parameters, not rays.
- **The test mirror can't calibrate the screen.**
  - With a flat mirror, any mirror plane combined with the matching screen pose gives identical images, for any number of cameras. A weakly curved mirror is nearly as degenerate, and the error lands in its tilt and curvature: exactly what is measured.
  - A screen point error δ turns the reflected ray by about δ/L and the normal by half of that, δ/(2L). A rough 5 cm hint is 3–4 orders of magnitude too coarse.
  - So the geometry comes from calibration and the direct view, and calibration parameters stay out of the fit. Any later extra unknown is added alone, first on synthetic data, after checking the Jacobian's rank.
- **Two camera positions** are the right number: stereo fixes the height, and more positions don't replace the screen calibration. Their baseline matters: from similar directions the two normals change alike with depth, and the depth minimum gets shallow.
- **Fit output in `mirror/fit`.** G+Smo's THB data maps onto `degree`, `knots`, `refinedBoxes` (`[level, lowerX, lowerY, upperX, upperY]` in element indices) and `coefficients` in G+Smo's basis order. Fit statistics are kept per data set, one per camera, so a miscalibrated camera stands out. `p99` sits next to `max`, because one bad point at the rim can set `max` alone.

## Simulation

- **Same pipeline as reality.** The simulation renders images and passes them to the same decoding and fit. The truth (`simulated` nodes, the reference mirror, the camera positions) stays apart from what the reconstruction assumes (`calibration` nodes).
- **One renderer, two modes.** `CameraSimulated::capture(aMode)` makes the rays, `mMirrorRef.reflectLight()` follows them to the screen, and the camera turns what they see into the image.
  - `cRealistic`, for the measurement: `pupilSamples` rays per pixel, sampled and jittered as below, with shot noise.
  - `cFast`, for the aiming preview: one ray per pixel, the backtrace ray through the conjugate point of the pixel centre, without jitter, vignetting or shot noise.
  - Both run the rest of the camera's signal chain and give the same kind of image, so the preview clips where the camera would. The chain runs once per pixel and costs nothing next to the tracing.
  - `cFast` leaves the noise state alone, so aiming before a measurement doesn't change its images.
  - Rejected: a separate preview renderer. It would copy the mirror intersection and the screen lookup, and the copies would drift apart.
- **`Mirror` traces, its subclasses only describe the surface.** The tracing is written once, in `Mirror::reflect()`. A subclass's `reflectLight()` and `reflectLocations()` pass it a `Mirror::Surface`: the height and its gradient at points of the mirror frame, the aperture radius, and a bound on the height over the aperture. `reflectLight()` goes on through `Mirror::traceToScreen()` to `DisplaySimulated::getScreenHits()`.
  - A ray whose stretch between the two planes of that bound stays outside the aperture cylinder misses without evaluating the surface. Most direct-view and background rays end there.
  - The other rays solve g(t) = p_z + t·d_z − f(p_xy + t·d_xy) = 0 by Newton's method. That stretch brackets the root, and bisection takes over where a Newton step would leave it, so the iteration can't diverge. The unconverged rays of a batch are evaluated together. The surface is evaluated only in the aperture, where the bound holds: an iterate outside it is moved radially onto its edge. A ray that doesn't converge misses.
  - A ray hits where r ≤ `radius`, from the front (d·N < 0 with N = (−f_x, −f_y, 1)), and reflects to d − 2(d·n)·n.
  - A ray that misses the mirror goes on unreflected, so the direct-view band renders through the same call. One that misses the screen too sees nothing. The mirror's edge and back aren't modelled, so a ray through them goes on too.
  - `reflectLocations()` ends at the calibrated screen (`Display::getLocations()`) for the fit, through `Mirror::traceToLocations()`. A ray that misses the mirror gets NaN, and the display isn't asked about it, so the columns stay in the order of the rays and the fit can drop the misses.
  - The THB spline's bound comes from its coefficients, because the truncated basis is non-negative and sums to 1.
  - Why: the intersection, the reflection and the screen lookup don't depend on the surface. Copies in the subclasses would drift apart, and the Zernike one is private, so a fix in the public copy wouldn't reach it.
- **Screen hits, cached per pose.** `reflectLight()` gives, for each ray, the screen pixel it lands on and the simulated luminance falloff at its incidence (`Display::getScreenHits()`), not its light. So its result doesn't depend on what the screen shows.
  - Every capture from one pose uses the same rays (see the pupil sampling below), so `CameraSimulated` traces once per pose and keeps the hits. A pattern is then a lookup: the panel's luminance once per screen pixel (`Display::getLuminances()`), then a sum per camera pixel.
  - The key is the camera's pose, the reference mirror's pose and the mode. Only a finished trace is kept, so a cancelled one leaves nothing behind.
  - One pose is kept at a time. So the measurement captures every pattern from one camera position before the other, as a real camera moved by hand must anyway.
  - About 8 bytes per ray: the pixel index in 32 bits and the falloff as a float. That is about 2 GB at 8.3 MP and 32 samples. A float's relative error of 6·10⁻⁸ moves a bundle's centroid on the screen by far less than a nanometre.
  - Why: a realistic trace is estimated at about a minute on 8 cores, at about 1 µs per spline evaluation (not measured yet), and a measurement takes tens of captures per position. Tracing every pattern would repeat identical work.
- **Both display functions are virtual in `Display`**, because `Mirror` and `Camera` hold a `Display&`, and only the simulated display can answer them. `DisplayReal` throws `std::logic_error`, as `Deflectometry::captureSimulated()` does in a real run.
- **Rendering in parallel.**
  - A chunk of the `ThreadPool` loop is one image row. Background rows are cheap and mirror rows expensive, and the shared counter balances them. Each chunk writes only its own row. Progress and cancellation go per row.
  - A row's rays and hits are `PerThread` scratch, filled through output parameters, so the 6 MB of a row isn't allocated again for every row.
  - Two random streams, both seeded per row, so the image doesn't depend on the thread count. The pupil samples and the jitter take only the row, so they are the same in every capture, with the noise off too. The shot noise takes the noise seed, the number of realistic captures so far and the row.
  - The camera sends only the samples that pass the vignetting curves, a pixel's next to each other, and keeps the count per pixel. So the mirror handles every ray on its own and needs no bundle information.
- **The rays go into the reference mirror's frame**, from `mMirrorRef`'s pose. `Camera::mTransform2mirror` follows `mMirrorFit`, which is what the reconstruction assumes.
- **The rays come from a protected virtual of `CameraSimulated`**: the calibration model in the public build, the goptical lens in the private `CameraFit<CameraSimulated>`. goptical's tracer needs a ThreadSanitizer check of its own, and probably one tracer per thread.
- **Pupil sampling.**
  - Every pixel gets the same disc area and number of samples (`pupilSamples`), centred on its `entrancePupilX/Y`. Samples outside the vignetting curves are blocked but counted, so the visible fraction comes out by itself, and the on-axis pixel gives 1.
  - With mild vignetting, the surviving samples are shifted so that their mean lands on `entrancePupilX/Y`, the calibrated ray.
  - This holds for narrow-field lenses with mild vignetting (20–25° field). There is no separate vignetting map on the sensor.
  - The rest of the étendue is cos⁴ of the calibrated ray's angle to the axis: 5 % at 9.3°, 9 % at 12.1°.
- **PSF by jitter, not by convolution.** For each pupil sample, the sensor point is jittered uniformly over the pixel area and by a Gaussian of σ(r) from `spread`; the conjugate point is evaluated there.
  - Rendering through the private simulated lens, the traced bundle supplies the aberrations, so the Gaussian is diffraction alone: σ = 0.42·λ·N, with λ = `wavelength` and N = `fStop` (`Camera::getDiffractionSpread()`). The lens is traced at the same λ. Then the simulated truth has every part that the calibrated `spread` is meant to recover.
  - It is a Monte Carlo estimate of the convolution, without extra rays.
  - A σ that varies across the field costs nothing.
  - Mirror edges come out right, because jittered rays that miss the mirror bring only what they see beyond it.
- **Noise.** Shot noise is simulated even though it averages out in the fit. Without it, quantization error depends only on the phase and appears as a structured ripple at harmonics of the fringe frequency, which reality doesn't have.
- **Ambient light.** A constant offset cancels in the phase. It harms through shot noise and clipping, which the simulation shows.
- **Display model.** Each display pixel is uniformly lit, with no subpixels or gaps. That is valid while the footprint covers at least 3 screen pixels.
- **What the public build can study.** Display calibration errors, by typing a true display and a slightly wrong calibration. Camera calibration errors need the private lens model, because the public build renders and reconstructs with the same camera calibration.
- **Validation steps.**
  - A flat, then a sphere, then freeforms.
  - Decoding checked separately from geometry, against the screen points traced through the true mirror.
  - The stereo search's depth error, while varying baseline, distance and noise.
  - The single-ray floor, as above.
  - A deliberately wrong calibration, to see the systematic error it causes.

## Hardware

- **Camera.**
  - Monochrome: because a Bayer filter and demosaicing couple neighbouring pixels in color cameras.
  - Linear raw output with 10–12 bits, gamma and all automatic processing off, manual exposure and gain.
  - A global shutter is optional, because the scene is static. Example: industrial cameras with Sony IMX264 or IMX250, 5 MP with 3.45 µm pixels.
- **Camera resolution: 2–5 MP, and at least about 1000 rows.** Calibration matters more than resolution. The numbers are for the test setup: a 160 mm mirror 514 mm from the camera, a 25 mm lens at f/8, 3.45 µm pixels.
  - The pixel count doesn't set the slope accuracy. A pixel's slope comes from its decoded phase and the calibration. More pixels sample the mirror more finely and give the fit more data to average, but more frames average as well.
  - The oblique view is the bottleneck. Seen at 71° from its normal, the mirror's 160 mm shrink to about 52 mm along the image height. It gets about 2360 columns of 0.07 mm, but only about 770 rows of 0.21 mm.
  - The figure, zones and a turned edge a few mm wide need about 300–400 samples across the diameter in the worst direction. With the mirror in about 37 % of the image height, that takes about 1000 rows.
  - The optics cap the gain from more pixels. At f/8 the diffraction spot, 2.44·λ·N = 10.7 µm, covers 3 pixels. Along the view the mirror is about 150 mm deep, so with the focus at its centre its near and far ends blur by 21–28 µm on the sensor. That is 6–8 pixels, a mirror strip about 1.4 mm long.
  - 5 MP still pays: margin for mirrors that fill less of the frame, 2×2 binning, and more direct-view correspondences for the pose. It costs data volume and fit time.
- **Lens.** A fixed focal length C-mount lens, 12–25 mm, with low distortion and lockable focus and iris. Slight telephoto with a 20–25° field, so vignetting stays mild.
- **Display.**
  - IPS or OLED: gamma and brightness change less with the viewing angle than on TN or VA panels.
  - The datasheet's pixel pitch is verified, because every distance scales with it.
- **Colour.** Calibration and measurement use the same colour channel, ideally green, because lateral chromatic aberration depends on the spectrum.
- **Stray light.** The direct view puts the bright screen into the lens, and ghost reflections can carry fringes into the mirror region, where they don't cancel. A lens hood and black surroundings help.
- **Reference surfaces** for validation: a front-surface flat and a sphere of known radius.

## Open

- `Deflectometry` may split into `acquire()` and `reconstruct()`, with a saved dataset between them: capture once, reconstruct many times.
- itom's `GLDisplay` switches patterns asynchronously, with vsync off, 8-bit textures and X11-only placement. A display plugin of our own would fix these: vsync, waiting for the frame swap plus the settle time, full screen on a chosen monitor, optionally 10 bits.
- The screen's cover glass (`coverThickness`): the simulated display refracts at its top (`DisplaySimulated::getScreenHits()`), but the backtrace (`Display::getLocations()`) still sees the bare pixels.
- Visualization: a VTK view in the GUI, and optionally a glTF export for Blender. Field-of-view pyramids from the real backtrace rays of the border pixels.
- Whether the direct-view band pins the pose down to the µrad level is a simulation question. The band should be as large and spread as possible, ideally overlapping the screen region the reflections use.
- The test setup views the mirror at about 71° from its normal. There the left–right slope moves the reflected ray only 0.37 times as far as the front–back slope does, so its noise and calibration errors grow almost threefold. Both cameras look from the front, so stereo doesn't help. A less oblique view would also give more rows on the mirror and need less depth of field. How far the cameras can move toward the mirror's normal without blocking the screen or losing the direct-view band is a simulation question.
- `Camera::capture()`, the decoding and the fit are still TODOs. Neither transfer function is applied yet.
- `blueprint.yaml` lists both reference mirror formats as a template; a real file has one.

## YAML nodes and members

| YAML node | Class::member | Reason |
| --- | --- | --- |
| `simulation` | `Deflectometry::mSimulation` | One file format for both modes. It selects the simulated or the real camera and display; the reconstruction is the same. |
| `wavelength` | `Deflectometry::mWavelength` → `Device::mWavelength` | The effective wavelength in mm, 0.00055 (550 nm) in the files: the display white weighted by the camera's sensitivity. Required. Top level, because camera and display must use the same one. It sets the diffraction blur, σ ≈ 0.42·λ·N, the wavelength the simulated lens is traced at, and later the cover glass's refraction. 50 nm off changes σ by 9 %, about the accuracy `spread` needs. |
| `threads` | `Deflectometry::mThreadCount` → `ThreadPool` | Optional. The threads for the parallel loops, the calling one included. 0 or missing is one per core. Written back as read, so 0 stays 0 and the file suits any computer. Fewer threads keep a core free for the GUI, and 1 runs everything in the calling thread. The results are the same for any count. At most 1024, to catch typing errors. |
| `noise/seed` | `Noise::mSeed` | Reproducible noise, so a changed result comes from a changed code or file. 0 turns it off. |
| `phaseMeasure/type` | `Deflectometry::mPhaseMeasure` | 3 is public. N-step shifting is blind to harmonics up to N−2: 3 steps see the 2nd harmonic of a nonlinear response, 7 steps suppress up to the 5th. More frames cost little time, but give drift more chance. |
| `phaseMeasure/dual` | `PhaseMeasureDual::mFrequencies`, `mPhaseShiftCounts` | Two fringe frequencies unwrap the phase: the coarse one picks the period, the fine one gives the precision. Whole periods over the screen make scattered light the same in every phase step, so it cancels. |
| `cameraPositions` | `Deflectometry::mCameraPositions`, `MirrorThbs::mCameraPositions` | One calibrated camera at 2 positions forms the stereo pair, so both views share one calibration. The location is the entrance pupil centre, the calibration's origin. Simulation: the poses the simulated camera captures from. Real, optional: the target poses that Tools/Aim cameras draws the ghost for, the mirror rim and the screen edges as the camera model images them. Real runs will estimate the actual positions from the direct view. |
| `ambientLight` | `Deflectometry::mAmbientLights` → `Camera::mAmbientLight` | Simulation only, one value per position, relative to display white. Each position sees its own ambient. It cancels in the phase and harms through shot noise and clipping. |
| `mirrorPosition` | `Mirror::mTransform2world` | Pose of the reference and the fitted mirror. Needed exactly at first, approximately later: it sets the mirror frame, the height field's domain and the depth range of the stereo search. The shape comes from the measurement. |
| `mirror/reference/thbSpline` | `Deflectometry::mMirrorRef` (`MirrorThbs`), `CameraSimulated::mMirrorRef` | Simulation only: the true mirror. Real runs ignore it. Same format as the fit. |
| `mirror/reference/zernike` | `MirrorZernike` (private) | Analytic test surfaces in the OSA/ANSI convention. Opticians' language, but global, so only for references and diagnostics. |
| `mirror/fit` | `Deflectometry::mMirrorFit`: `MirrorThbs::mRadius`, `mValidRadius`, `mSurface` | The measured mirror, a cubic THB height field (see above). `radius`: rays outside the aperture are rejected. `validRadius`: the surface is trusted only where data was fitted. A spline in the input is rejected; the fit writes its result here. |
| `camera/resolution`, `pixelSize`, `bitDepth` | `Device::mWidth`, `mHeight`, `mPixelSize`, `mBitDepth` | Shared by camera and display. The bit depth is 8..16; the display supports only 8 for now. 12 camera bits make quantization negligible next to the shot noise. |
| `camera/plugin` | `CameraReal::mPlugin` | Real runs only. The itom grabber plugin of the camera, OpenCVGrabber for now. Required and not empty. |
| `camera/settings` | `CameraReal::mSettings` | Real runs only. Camera-specific settings that the other keys don't cover, a map of strings to strings, empty for now. Required, `{}` if empty. |
| `camera/id` | `CameraReal::mId` | Selects the V4L2 device. |
| `camera/directCalibrationViewBand` | `Camera::mDirectCalibrationViewBand` | The top band sees the screen directly: the camera pose of every run, the stereo pose, and a drift check. |
| `camera/fStop` | `Camera::mFstop` | Fixed between calibration and measurement, because it moves the pixels' pupil crossings. It balances contrast and depth of field against light and diffraction. |
| `camera/focalLength` | `Camera::mFocalLength` | Optional, the lens's effective focal length in mm, for aiming an uncalibrated camera. Real: typed in from the lens's datasheet. Simulation with the calibration code and a lens: goptical traces it paraxially at the top-level `wavelength` (`CameraFit::computeFocalLength()`), rounds it to 1 nm, so it reads back as the same double on every build, and writes it in place of the read value. `Camera::getFocalLength()` prefers the calibration: the thin-lens f = s·m / (1 + m) of the object imaged at the image centre, with both principal planes in the entrance pupil, 0.3 % long for the test files' Tessar. The pinhole image distance is f·(1 + m), not f: 5 % more at the test files' focus. |
| `camera/exposure`, `gain`, `fullWell` | `Camera::mExposure`, `mGainDb`, `mFullWell` | The simulation uses them for signal and shot noise. For real runs they are documentation. The exposure must pass the flicker check; whole refresh periods are the default. Gain is in dB as in GenICam; one ISO doubling is +6 dB. `fullWell` is the EMVA 1288 saturation capacity at 0 dB, a datasheet value, so negative gain is rejected. |
| `camera/quantumEfficiency` | `Camera::mQuantumEfficiency` | Electrons per photon at the top-level `wavelength`, read off the sensor's QE curve, in (0 : 1]. It stands for the average over the display white. Only the simulation uses it, for a missing `responsivity`. For real runs it is documentation. The test files and the blueprint have 0.88, the IMX585 mono's at 550 nm, between 91.2 % at 500 nm and 80.9 % at 656 nm. |
| `camera/simulated/responsivity`, `lensTransmission` | `CameraSimulated::mResponsivity`, `mLensTransmission` | Not settings but the setup's light budget, split by device: on the optical axis a pixel collects π/4 · `whiteLuminance` · `lensTransmission` / `fStop`² · `responsivity` electrons per second from display white (`CameraSimulated::getWhiteElectronRate()`), so a new f-stop or display needs no hand-scaling. `responsivity` is in electrons per lux·second: pixel area × quantum efficiency × photons per lumen of the display white. Measured on the real setup and copied in, so the simulated shot noise matches. Optional: without it pixel area × `quantumEfficiency` × 9·10¹⁵ photons per lumen (`CameraSimulated::csPhotonsPerLumen`, LCD white at about 300 lm/W), and then it isn't written back, so it follows a changed `quantumEfficiency` or `pixelSize`. It scales with the mirror's reflectance (about 4 % for bare glass, 90 % for aluminium). `lensTransmission` is typed in, about 0.9 for a multi-coated lens: the coatings decide it, and neither the lens data nor goptical knows them. The working f-number N·(1 + m/p) gives a few % less light; a measured responsivity contains that. |
| `camera/simulated/transferFunction` | `CameraSimulated::mSimulatedTransferFunction` | The camera response to simulate, so that the simulation can calibrate its correction. |
| `camera/simulated/lens`, `frontFromSensor`, `openFstop` | `CameraSimulated::mLensElements`, `mFrontFromSensor`, `mOpenFstop` → `CameraFit::mLens` | The true lens for simulated calibration, a public design of a similar type. `frontFromSensor`, the front vertex's distance from the sensor, sets the focus by hand. The stop radius is scaled by `openFstop`/`fStop`. The public code reads and writes them, so they survive a save. |
| `camera/simulated/pupilSamples` | `CameraSimulated::mPupilSamples` | Optional, the rays per pixel of a realistic capture. 32 if missing, and written back, so a later default doesn't change an old experiment. They are the quadrature over the pupil: more samples bring the rendered bundle's centroid closer to the exact one, and cost time and cache memory in proportion, about 66 MB per sample at 8.3 MP. The simulation chooses the number: the decoded phase must stop changing when it doubles. Positive and at most 256, to catch typing errors: 256 would take about 17 GB of cache. |
| `camera/calibration/transferFunction` | `Camera::mCorrectingTransferFunction` | Linearizes the frames before anything else. The display's pre-compensation can't remove a camera nonlinearity (see the signal paths). Industrial cameras are typically linear within 1 %, which is still about 10 mrad with 3 steps. |
| `camera/calibration/vignetting/outer`, `inner` | `Camera::mVignettingOuter`, `mVignettingInner` | The two curves bounding each pixel's bundle on the entrance pupil, for rendering. 5–10 % accuracy is enough. |
| `camera/calibration/entrancePupilX`, `Y` | `Camera::mEntrancePupilX`, `mEntrancePupilY` | Where the pixel's ray crosses the pupil plane Z = 0: the centroid of the visible pupil. Pupil aberration and vignetting move it by hundreds of µm at the field edge, and a vignetting model can't predict that to the needed 1 µm. So it is stored, not computed. |
| `camera/calibration/conjugatePointX`, `Y`, `Z` | `Camera::mConjugatePointX`, `mConjugatePointY`, `mConjugatePointZ` | The point imaged sharply on the pixel. With the pupil crossing it fixes the ray: a per-pixel ray model, not a pinhole with distortion, so it holds all the distortion. Across the ray the point needs µrad accuracy; along it, Z needs only about a tenth of the depth of field. All five are polynomials of the sensor position (x, y). Z needs both, not only the radius: a 0.1° sensor tilt tilts the focus surface by about 2°. |
| `camera/calibration/spread/middle`, `longEdge` | `Camera::mSpreadMiddle`, `mSpreadLongEdge` | The PSF's Gaussian σ on the sensor, for what the stigmatic bundle lacks at best focus: aberrations and diffraction (σ ≈ 0.42·λ·N with λ = `wavelength` and N = `fStop`: about 0.8 µm at f/3.45, 1.8 µm at f/8). Diffraction alone is its lower bound. Not defocus, which the bundle produces. σ, because independent sources add in quadrature. In mm, like all lengths, so it doesn't change with `pixelSize`. It grows with r², as astigmatism and field curvature do. |
| (none) | `Camera::mTransform2world`, `mTransform2mirror` | The camera pose. Its origin is the entrance pupil centre, simulated or real. |
| `display/resolution`, `pixelSize`, `bitDepth` | `Device` members | As for the camera. `DisplayReal` also quantizes its pre-compensated output. |
| `display/contrast`, `brightness` | `Display::mContrast`, `mBrightness` | Monitor menu settings in the monitor's own scale (DDC/CI VCP 0x12 and 0x10). The transfer function and black level are valid only with them. Documentation only; a check at the start of a run could catch a changed setting. |
| `display/whiteLuminance` | `Display::mWhiteLuminance` | The luminance of full white in cd/m², at the `contrast` and `brightness` settings, from the datasheet or a luminance meter. The simulated camera takes its light from it, see `camera/simulated/responsivity`. For real runs it is documentation, and the measured light budget is turned into the responsivity with it. Only its product with the camera's two factors matters. |
| `display/settleTime` | `Display::mSettleTime` | The wait in seconds from changing the displayed image to the start of the capture: the buffer swap, the monitor's input lag and the liquid crystal's response. A frame captured too early mixes two patterns, which biases the phase. 0.1 s in the files is a starting value until measured. Only the real display waits; the simulation only writes it back. Required, finite and non-negative. |
| `display/simulated/blackLevel` | `DisplaySimulated::mBlackLevel` | 1 / contrast ratio of the panel, relative to white. A scalar suffices in simulation, where the falloff handles the angle; real runs subtract a black frame. |
| `display/simulated/coverThickness`, `surfaceDeviation`, `transferFunction`, `luminanceFalloff` | `DisplaySimulated::mSimulatedCoverThickness`, `mSimulatedSurfaceDeviation`, `mSimulatedTransferFunction`, `mSimulatedLuminanceFalloff` | The display defects to simulate, so that the simulation can calibrate the corrections. Only the display has such a set: its corrections change the signal, while the camera's calibration only describes the lens. |
| `display/calibration/coverThickness` | `Display::mCalibratedCoverThickness` | The glass over the emitting layer, in mm, of refractive index 1.5; 0 means none. Its refraction moves the pixel an oblique ray sees sideways, about 60 µm per mm of glass at 10° from the normal. Required in both nodes, finite and non-negative. |
| `display/calibration/surfaceDeviation` | `Display::mCalibratedSurfaceDeviation` | Large panels deviate from a plane by 0.1–1 mm, and a screen point error δ tilts the normals by about δ/(2L). Rays hit this surface, not the ideal plane. |
| `display/calibration/transferFunction` | `Display::mCorrectingTransferFunction` | Gamma pre-compensation of the fringes, to suppress their harmonics. Essential with 3 steps, and it uses the 8-bit range evenly. If the panel's gamma depends on the viewing angle, no single pre-compensation fits every pixel; more phase steps protect then. |
| `display/calibration/luminanceFalloff` | `Display::mCorrectingLuminanceFalloff` | The phase doesn't depend on it, since it scales every phase step of a pixel alike. Needed only where absolute intensity counts: comparing simulated with real images, quality masks, separating it from the camera's vignetting. |
| (none) | `Deflectometry::mActualBlackImages` | A black frame per position, subtracted pixel by pixel (see Acquisition). |
| `camera/calibration/date`, `display/calibration/date` | `Device::mCalibrationDate` (`Timestamp`) | When the calibration was made, required in every calibration node. The geometry is recalibrated for every experiment, so the date shows whether a calibration belongs to the measurement. ISO 8601 to the second with the UTC offset, like 2026-12-05T18:49:57+01:00; the offset is kept, so the date is written back as read. A Z is read as +00:00. |
