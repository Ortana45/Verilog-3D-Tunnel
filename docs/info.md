<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is a zero-framebuffer, multiplier-free 3D demoscene ASIC that renders a real-time 60 FPS, 4-walled perspective tunnel on 640×480 VGA (`25.175 MHz` pixel clock) alongside frame-synced procedural audio—all within a single 1×1 TinyTapeout tile.

- **Floor & Ceiling Perspective (`1/dy`):** During the 160 free clock cycles of Horizontal Blanking, a 13-cycle bit-serial restoring divider computes `inv_dy = 16384 / |y - horizon_y|` for the upcoming scanline. A shared 16-bit accumulator (`u_acc`) is pre-loaded via a 9-cycle shift-subtract (`-center_x * inv_dy mod 65536`) and then stepped by `+inv_dy` each visible pixel with a single adder.
- **Left & Right Walls (Unified Log/Antilog Engine):** When `|x - center_x| > |y - horizon_y|`, a leading-one normalizer and compact parabolic log/antilog corrector compute both wall depth (`16384 / |dx|`) and vertical wall texture coordinate (`|dy| / |dx|`) with zero hardware multipliers, matching the floor and ceiling seamlessly at all four 90° corners.
- **Shading, Camera Sway & 4×4 Bayer Dithering:** A zero-LUT Lissajous figure-8 oscillator smoothly moves the vanishing point during V-Blank. Procedural textures (Neon Grid + Checkerboard, Cyber Brick + XOR Tunnel, Plasma Warp Rings) are shaded with inverse-Z distance fog, perspective corner ambient occlusion, and a beat-pulsing horizon core into internal `RGB444`, then dithered down to Tiny VGA `RGB222` using an algebraic 4×4 ordered Bayer matrix (2 XOR gates, zero ROM).
- **Frame-Synced Audio Synth:** Clocked by the HSYNC pulse (`~31.47 kHz`), a 4-chord Synthwave arpeggiator (`Am–F–C–G`), sawtooth sub-bass, and multiplier-free Bytebeat rhythm track `frame_cnt` so the tempo and horizon pulse stay mathematically locked. The 8-bit mix drives a 25.175 MHz 1st-order Delta-Sigma DAC on `uio_out[7]`.

## How to test

1. Supply a **25.175 MHz** clock (`clk`) and pulse `rst_n` low to reset.
2. Connect a **Tiny VGA Pmod** to `uo_out[7:0]` and a VGA monitor (640×480 @ 60 Hz).
3. Optionally connect an **Audio Pmod** (or simple RC low-pass filter + speaker/amp) to `uio_out[7]`.
4. Use the `ui_in[7:0]` DIP switches / inputs to control the demo live:
   - `ui_in[1:0]`: Texture mode (`00` Neon Grid + Checkerboard, `01` Cyber Brick + XOR Tunnel, `10` Plasma Warp Rings, `11` Auto-Cycle every ~8.5 s)
   - `ui_in[3:2]`: Color palette (`00` Synthwave Magenta/Cyan, `01` Matrix Green, `10` Amber CRT, `11` Ice/Fire)
   - `ui_in[4]`: Ordered 4×4 Bayer dithering (`1` = ON, `0` = OFF)
   - `ui_in[5]`: Speed / Turbo (`0` = normal cruise / 112.5 BPM, `1` = 2× hyperdrive / 225 BPM)
   - `ui_in[6]`: Audio mute (`1` = mute, `0` = unmute)
   - `ui_in[7]`: Figure-8 camera sway (`1` = ON, `0` = centered)

## External hardware

- **Tiny VGA Pmod** on `uo_out[7:0]` (standard TinyTapeout RGB222 + HSYNC/VSYNC pinout) + 640×480 VGA monitor.
- **Audio Pmod** (optional) on `uio_out[7]` (1-bit Delta-Sigma DAC output; works with the TinyTapeout Audio Pmod or a simple RC low-pass filter).
