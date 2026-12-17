# Wireless IMU Motion Controller

Final project for **MUSIC 1443, Fall 2026**.

Tilt and shake an ESP32 + MPU-6050 board (with one button) to control sound and particle visuals in Max/MSP. The board sends motion data over Wi-Fi as OSC (UDP, port 7400) at 100 Hz.

## Controls

| Input | Sound | Visuals |
|---|---|---|
| Tilt left/right | Stereo pan | Particles pushed left/right |
| Tilt forward/back | Filter brightness | Particles pushed up/down |
| Shake | Noise burst | Particles scatter, color shifts |
| Button | Changes pad pitch and resonance | Switches particle motion mode |

## Files

- `imu_osc.ino` - ESP32 sketch (reads IMU, sends OSC)
- `Choe_12-8-2026_FINAL.maxpat` - Max patch (synth + Jitter visuals)
- `particles.js` - particle simulation (keep in the same folder as the patch)

## How it works

- **Tilt:** the ESP32 reads the accelerometer (in g), smooths it with a low-pass filter (`f += 0.15 * (a - f)`), subtracts the resting offset, and divides by 0.70 g (about 45 degrees) to get tilt from -1 to 1.
- **Shake:** a still board reads 1 g total, so a shake is detected when `abs(|a| - 1) > 0.8 g`.
- **Pan:** equal-power, `L = cos((x + 1) * pi/4)` and `R = sin((x + 1) * pi/4)`, so loudness stays constant.
- **Filter:** `cutoff = 200 * exp((y + 1) * 1.49787)`, which maps tilt to 200-4000 Hz on an exponential scale.
- **Particles:** each particle follows the curl of a 3D simplex noise field, which makes smooth swirling paths. Tilt adds a push, and a shake gives each particle a random kick.

