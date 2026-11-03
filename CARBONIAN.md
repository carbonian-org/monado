# Carbonian's fork of Monado

Private, like Carbonian's foot. `main` is upstream Monado (gitlab.freedesktop.org/monado/monado) plus Carbonian's
commits; rebased onto upstream when it moves. The Carbonian distribution builds this tree without X11, XCB, SDL2 or
OpenCV (carbonian-control `tools/build-monado.sh` locally; the factory will package it). Measurements and the
reasons behind each change: carbonian-control `reports/monado-study.md`.

What it changes, for the Oculus Rift CV1 on a seated desk:

- Rift constellation tracking of the Touch controllers (upstream MRs !2941 and !2978, ported to the fused tracker),
  controllers that wake late joining the tracker, and the controllers on the tracker's tracking origin.
- The Touch IMU's 45-degree tilt from the LED model; IMU-only orientation with the tracker's world offset settled
  before use; candidates gated by the IMU's orientation; tracked devices claiming their blobs first.
- Seated guards (reach, speed), the position held while no camera sees a device and glided back, searches seeded
  from the last seen position, and the fusion's prediction bounded.
- The radio thread surviving a controller that does not answer (haptics sent, not waited for; bounded waits) and a
  stale IMU freezing the orientation.
- Sensor (rig) calibration saved and loaded per sensor serial (~/.config/monado/rift/sensor_poses.json).
- Optical tracking only while a session runs (idle ~120% -> ~7% of a CPU); XRT_SESSION_HOOK (on/off at the first
  session and the last); st/oxr rebinding from the suggested profile that maps the most binding points.
- Cost: the deep search rate-limited and time-budgeted, one Ceres thread per fusion solve, one solve per exposure,
  the vblank thread sleeping and registering every 10th frame (NVIDIA), real-time threads at the priority the user
  may take, threads named (and names cut to Linux's 15 characters).
- The desktop's mouse as the gaze for apps (XR_EXT_eye_gaze_interaction): drivers/carbonian_pointer, a direction
  round the head the compositor's mouse turns (CARBONIAN_GAZE mouse|head|off); optical tracking from the session's
  creation; an idle watch (RIFT_IDLE_TRACKING_HZ: a few frames a second while no session runs, the headset kept);
  carbonian-vr-home not counted for XRT_SESSION_HOOK; the CV1's IPD reading logged; RIFT_LENS_SCALE (a test knob:
  away from 1 the world swims, the lens model is right as it is).
- Recording for offline work: RIFT_IMU_RECORD_DIR (raw IMU, the Touch poses given out), CONSTELLATION_TRACKER_TIMING.

Worth proposing upstream (each needs an account on gitlab.freedesktop.org): the tracking origin ordering, the IMU
tilt, the radio thread ending on any error and its unbounded wait, the vblank thread on NVIDIA, the Ceres pool size,
SCHED_FIFO at the platform maximum.
- A phone as the head (SIMULATED_PHONE=1, drivers/simulated): the simulated HMD takes its orientation from the phone's game
  rotation vector over USB tethering (the app listens on :7701, the driver connects to the USB interface's neighbour, or
  SIMULATED_PHONE_HOST), yaw straightened at each connection; the app and its tools are carbonian devtools/vr/phone.
- A phone compositor target (XRT_COMPOSITOR_FORCE_PHONE=1, compositor/main/comp_window_phone.c): no window, nothing presented (so
  it runs on the NVIDIA GPU's graphics queue); after each frame the image is copied to host memory and written, with the frame id, the
  head's pose at the display time and the time, to an encoder (XRT_PHONE_ENCODER, carbonian devtools/vr/phone/phone-encode: NVENC H.264
  over USB tethering to the phone's app). The simulated HMD takes the phone's size and 90 degrees per eye when SIMULATED_PHONE is on.
- The phone target encodes with NVENC called directly (compositor/main/comp_phone_nvenc.c, when ffnvcodec's headers are found by
  pkg-config: libffmpeg-nvenc-dev, MIT, header only; CUDA and NVENC are opened at run time, nothing is linked): one unit per frame,
  synchronous, so a frame's pose is paired with it exactly; a thread sends from a one-message mailbox (a stalled phone costs frames, not
  latency; a second without taking data drops the connection and the next frame is an IDR). Without the headers, or without NVENC, the
  target keeps handing its frames to the encoder program (ffmpeg).
- A recording tap in the phone target: while $XDG_RUNTIME_DIR/carbonian-vr-phone-record exists, its first line names a file the encoded units (both
  eyes side by side, no lens distortion) are appended to as a raw H.264 stream, starting on a key frame (looked at every 30 frames); frames are
  encoded while recording even with no phone. `carbonian-vr-phone record --eye left|right|both` uses it.
- A flat view for the phone (SIMULATED_PHONE_FLAT=1, SIMULATED_PHONE_FOV=deg, XRT_PHONE_VIEW=flat): the simulated HMD becomes two eyes the size of the whole screen (4800x1080,
  each lens at the middle of its half, the flat field of view per eye) and the phone target encodes only the left half (the NVENC input copies a crop: a source stride),
  so the phone shows one view over all its pixels with no lenses. The home knows only OpenXR's stereo view configuration, so the runtime keeps rendering two eyes
  (twice the pixels; a real single view needs the home to take PRIMARY_MONO).

