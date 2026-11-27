Stereo Vision
============

A C++ [YARP](https://github.com/robotology/yarp) library that provides the **iCub** robot with stereo vision capabilities.

[![ZenHub](https://img.shields.io/badge/Shipping_faster_with-ZenHub-435198.svg)](https://zenhub.com)

## Installation

##### Dependencies
- [YARP](https://github.com/robotology/yarp)
- [iCub](https://github.com/robotology/icub-main)
- [icub-contrib-common](https://github.com/robotology/icub-contrib-common)
- [OpenCV](http://opencv.org/downloads.html) (**>=2.4** and with **SIFT** features available)
    1. Download `OpenCV`: `git clone https://github.com/opencv/opencv.git`.
    2. Checkout the correct branch/tag.
    3. Download the external modules: `git clone https://github.com/opencv/opencv_contrib.git`.
    4. Checkout the **same** branch/tag as above.
    5. Configure `OpenCV` by filling in **`OPENCV_EXTRA_MODULES_PATH`** with the path to `opencv_contrib/modules` and then toggling on all possible modules.
    6. Compile `OpenCV`.
- [SiftGPU](https://github.com/pitzer/SiftGPU) (optional but suggested for better performance)
- [CUDA](https://developer.nvidia.com/cuda-downloads) 

We also make use of [LIBELAS](http://www.cvlibs.net/software/libelas/) for computing disparity maps, but there is no need to download it, since it is incorporated inside this code. For more information about how we incorporate the library, please see this [README](./lib/include/iCub/stereoVision/elas/README.md).

### ARM64 / Jetson Orin NX

On x86, LIBELAS continues to use the original SSE implementation. ARM64 builds
use [sse2neon](https://github.com/DLTcollab/sse2neon) to translate the same
intrinsics to NEON. Install its header or provide the directory containing
`sse2neon.h` through `SSE2NEON_INCLUDE_DIR`. This dependency is only required on
ARM64; CMake does not download it automatically. On ARM64, installation also
copies the header alongside LIBELAS's public headers.

For example, after installing YARP, iCub, icub-contrib-common and OpenCV for the
target platform:

```bash
git clone https://github.com/DLTcollab/sse2neon.git ../sse2neon
cmake -S . -B build-orin \
  -DCOMPILE_LIB=ON \
  -DSSE2NEON_INCLUDE_DIR="$PWD/../sse2neon" \
  -DUSE_SIFT_GPU=OFF \
  -DUSE_DISPARITYMODULE=ON \
  -DUSE_DISPARITYMODULE_GUI=OFF \
  -DSTEREO_CUDA_ARCH=87
cmake --build build-orin -j2
```

`DisparityModule` requires the CUDA toolkit and OpenCV built with the
`cudastereo` and `ximgproc` modules. Disabling its GUI does not remove these
dependencies. To build just the library without CUDA, use
`-DUSE_DISPARITYMODULE=OFF` instead.

The existing FindCUDA build is retained for older CMake installations:

- `STEREO_CUDA_ARCH` selects a single compute capability without a dot. Its
  default is `61` on x86 and `87` on ARM64 (Orin). Set it explicitly for other
  ARM64 GPUs or when cross-compiling.
- `STEREO_CUDA_HOST_COMPILER` optionally overrides nvcc's host compiler. The
  previous `gcc-7` default is retained for GNU/x86 builds with CUDA older than
  11. Newer CUDA and ARM64 builds use `CUDA_HOST_COMPILER` from FindCUDA. Set
  `-DSTEREO_CUDA_HOST_COMPILER=gcc-7` to select it explicitly, or set it to an
  empty string to use FindCUDA's compiler selection. Choose a host compiler
  supported by the installed CUDA toolkit.
- CUDA 9 and newer use synchronized warp intrinsics; older toolkits retain
  the original intrinsics.

OpenCV 4.4 and newer use `cv::SIFT` from `features2d`; earlier OpenCV versions
retain their existing SIFT paths. `ximgproc` still requires OpenCV contrib when
building `DisparityModule`.

## Documentation

Online documentation is available here: https://robotology.github.io/stereo-vision.

## Implementation Details

### SFM: optional disparity and 3D

SFM keeps its original structure and RPC interface. Dense stereo is enabled by
`--computeDisparity true` (the default). Set it to `false` when another module,
such as FastFoundationStereo, computes disparity and depth:

```sh
SFM --from icubEyes.ini --SFMFile SFM.ini \
  --computeDisparity false
```

This mode retains `/SFM/rect_left:o`, `/SFM/rect_right:o`, `/SFM/match:o` and
`/SFM/rpc`. It skips ELAS/SGBM initialization and computation, display filtering
and world-image generation. Disparity/world ports are not opened and 3D RPC
queries return `NACK`; `calibrate`, `save` and `getH` remain available.
The parameter is selected at startup. `--from icubEyes.ini` loads the camera
calibration, while `--SFMFile SFM.ini` loads the separate reference HN and eye
positions, as in the original module. `save` updates that reference file.
`SFM.ini` is the default when `--SFMFile` is omitted.

For `projection fisheye`, connect the **already undistorted and statically
rectified** outputs of dualCamCalib to `/SFM/left:i` and `/SFM/right:i`.
SFM reproduces the static fisheye geometry using the same `icubEyes.ini`, image
resolution, `balance`, `fovScale` and focal-length fallback, then applies only
the residual dynamic rectification. Focal lengths and principal points stay
fixed. Save continues to store physical-camera HN and reference eye positions
in the separate geometry file; it does not change the upstream calibration.
Legacy pinhole input retains the original SFM path and `useCalibrated` behavior.

Rectification matrices and maps are updated only at the first pair, when eye
version or vergence changes by `--rectificationThreshold` degrees since the
last applied pose (default `0.1`), or on explicit request. Changes accumulate
against that last pose, so slow motions eventually trigger an update too.
Use `0` to update on every nonzero encoder change. Smaller values track eye
motion more closely; larger values reduce map rebuilding but tolerate a
larger residual alignment error between updates.

The RPC command `rectify` requests an unconditional geometry/map update on the
next valid image pair and acknowledges the request immediately. It performs
no SIFT matching and does not change or save the reference calibration.
`calibrate` keeps its visual-refinement behavior and bypasses the threshold.

```sh
SFM --from icubEyes.ini --SFMFile SFM.ini \
  --computeDisparity false --rectificationThreshold 0.1
```

Cached maps are still applied to **every** output image pair; updating only
one image would leave subsequent pairs uncorrected. In rectification-only mode,
normal frames also skip the blocking gaze-pose RPC calls, since no root-frame
3D coordinates are produced. Fresh gaze poses are still read for calibration;
with dense 3D enabled, they remain updated each frame.

Build the updated library and SFM together; there is no additional executable
or common module to maintain:

```sh
cmake -S . -B build-sfm -DCOMPILE_LIB=ON -DUSE_SFM=ON \
  -DUSE_DISPARITYMODULE=OFF
cmake --build build-sfm -j2
```

Robot pose accuracy, camera/encoder timing and the threshold's effect on
alignment and frame rate still need validation on the robot.

The main classes introduced by this repository are the following ones:

- `StereoCamera`: handles everything related to the geometry of the stereo system.
- `DisparityModule`: implements the main logic driving the computation of the disparity map, exposing the ports through which an user can obtain both the disparity and depth maps. This is the only object which interfaces itself with the (optional) graphical user interface.
- `StereoMatcherNew`: carries out the computation and post-processing operations of the disparity map, by getting the rectified images directly from the `StereoCamera` being used.

### **Handling of the Stereo Parameters**

The stereo parameters are saved within the configuration file `SFM.ini`, and are loaded and saved at runtime. In case the parameters are not available in the configuration file (as in the case you run this new module on a PC for the first time), the usual default values are loaded.

### **Use of the Module with 640x480 images**

The module expects 320x240 images by default. It can be used with 640x480 images by invoking it with the `--use640` flag.

### **GUI**

This repository comes with a [GUI](https://github.com/Dovyski/cvui) which helps the user during the fine-tuning of the parameters of this module. 

The components (and the code related to) the GUI can be disabled by means of a toggle in the CMake configuration, named `USE_DISPARITYMODULE_GUI`. Disabling it, takes away the single header file representing the GUI base code, together with all the other bits of source related to it. Thus, compiling the module without the GUI included actually removes everything about it from the final result.

<p align="center">
  <img src="./assets/gui.png">
</p>

The GUI makes it now easier to recalibrate the stereo system, to save the calibration, to load default stereo parameters and to save the current ones. Once it is not useful anymore, it can be quitted, closing it for the rest of the execution.

When compiled with GUI functionalities, the module can be launched with the graphical interface by invoking it with the flag `--gui`.

### **Inserting a novel stereo matching algorithm**

It is possible to add a new stereo matching method by editing the content of just a few files. These are the steps to follow:

1. file `StereoMatcher.h`:

   - add a new function definition to be associated with the new matching method, i.e.:
   ```cpp
   void matchMethodX();

   ```

   - add a new item to the [enumeration](./modules/DisparityModule/StereoMatcher.h#L27) used to represent the different matching algorithms available:

   ```cpp
   enum SM_MATCHING_ALG {
       SGBM_OPENCV = 0,
       SGBM_CUDA,
       LIBELAS,
       METHODX
   };
   ```

2. file `StereoMatcher.cpp`:

   - implement the corresponding matching method, which might also rely on external libraries, or have additional dependencies (which handling is not described here, since it's specific to the new algorithm included):

   ```cpp
   void StereoMatcherNew::matchMethodX()
   {
     [...]
     // code executing the matching
     [...]
     this->disparity16 = resulting_disparity;
   }

   ```

3. file `DisparityModule.cpp`:

   - enrich the content of [line 246](./modules/DisparityModule/DispModule.cpp#L246), with the new algorithm available, adding a new **keyword** to select it at configuration time:

   ```cpp
   if (rf.check("sgbm"))
      this->stereo_matching = SM_MATCHING_ALG::SGBM_OPENCV;
   [...]
   else if(rf.check("methodX"))
      this->stereo_matching = SM_MATCHING_ALG::METHODX;
   ```

4. file `StereoMatcher.cpp`:

   - add the handling of the new matching algorithm in the [`switch`](./modules/DisparityModule/StereoMatcher.cpp#L67) within the `StereoMatcherNew::compute()` function:

   ```cpp
   case SM_MATCHING_ALG::METHODX:
      this->matchMethodX();
      break;
   ```

The following additional step is optional, and meant to be considered only if you plan to use this module with also the GUI functionalities:

5. (optional) file `cvgui.cpp`:

   - add a new checkbox to the radioButtons call at [line 114](./modules/DisparityModule/cvgui.cpp#L114):

   ```cpp
   this->updated |= cvuimine::radioButtons(frame, "Stereo Matching Alg.:", {"SGBM", "SGBM_CUDA", "LibElas", "MethodX"}, {20, 90, 190, 260}, 0);
   ```

   **NOTE**: you might want to enlarge the GUI window, since now there are more options in the radio buttons group associated with the choice of the stereo matching algorithm, this can be done by changing [line 60](./modules/DisparityModule/cvgui.cpp#L60) of the file:

   ```cpp
   int gui_width = 450;   
   ```

   the value 450 is the one specified for the width, when initially designed. Increasing this value will make the window a little bigger, correctly fitting your needs.

   - adding the new algorithm to the `switch` construct in `GUI::convertIDTOEnum()`:

   ```cpp
   switch(this->stereo_matching_id)
   {
       [...]
       case 3:
           this->params.stereo_matching = SM_MATCHING_ALG::METHODX;
           break;
   }
   ```

   - adding the new algorithm to the `switch` construct in `GUI::convertEnumToID()`:

   ```cpp
   switch(this->params.stereo_matching)
   {
       [...]
       case SM_MATCHING_ALG::METHODX:
           this->stereo_matching_id = 3;
           break;
   }
   ```

### **Known (negligible) issues**

A few things are not complete (however, they don't compromise the functionality of the module), and still require a quick correction each one:

   1. the implementation of the left-right consistency for the WLS filtering
   2. saving and loading the disparity map refinement threshold from the configuration file
   3. the original bilateral filtering is not working as supposed, since when the code has been moved on the iCub PC, the filtering is run but it looks like that the sigmaColor and sigmaSpace parameters are ignored. This is not critical at all, since that filtering process is very slow, and it can be substituted with the CUDA implementation of the bilateral filtering, which is now available. however this issue should be fixed at some point


## License

The files contained in this repository are licensed under the [GNU General Public License v2.0 later](http://www.gnu.org/licenses/gpl.html) (see the file [LICENSE](./LICENSE) for details), except the following files:
- files from the [LIBELAS](http://www.cvlibs.net/software/libelas/) library which have been incorporated into this code: see this [README](./lib/include/iCub/stereoVision/elas/README.md) for the specification of which files
