`default_nettype none

// =============================================================================
// TinyTapeout 1x1 Tile: Real-Time 60 FPS 3D Perspective Tunnel + Bayer + Synth
// Target: Sky130 (~837 standard cells, zero SRAM, zero multipliers/dividers)
// Video : 640x480 @ 60 Hz VGA (25.175 MHz pixel clock), Tiny VGA Pmod RGB222
// Audio : Frame-synced 4-chord arpeggiator + sub-bass + Bytebeat via 1-bit DS-DAC
// =============================================================================
module tt_um_vga_3d_tunnel (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // -------------------------------------------------------------------------
    // Helper Functions (Pure Combinational, Multiplier-Free, Verilog-2001)
    // -------------------------------------------------------------------------

    // Piecewise parabolic sine easing: maps 0..63 -> 0..62 (slope 1.5 then 0.5)
    function [5:0] ease6;
        input [5:0] a;
        begin
            if (!a[5])
                ease6 = a + {1'b0, a[5:1]};
            else
                ease6 = 6'd47 + {2'b00, a[4:1]};
        end
    endfunction

    // 4-bit quadratic arch correction for 256 * 2^(-x/64) = 256 - 2x - corr(x>>2)
    function [3:0] antilog_corr;
        input [3:0] m;
        begin
            case (m)
                4'd0:  antilog_corr = 4'd0;
                4'd1:  antilog_corr = 4'd3;
                4'd2:  antilog_corr = 4'd5;
                4'd3:  antilog_corr = 4'd7;
                4'd4:  antilog_corr = 4'd9;
                4'd5:  antilog_corr = 4'd10;
                4'd6:  antilog_corr = 4'd11;
                4'd7:  antilog_corr = 4'd11;
                4'd8:  antilog_corr = 4'd11;
                4'd9:  antilog_corr = 4'd11;
                4'd10: antilog_corr = 4'd10;
                4'd11: antilog_corr = 4'd9;
                4'd12: antilog_corr = 4'd8;
                4'd13: antilog_corr = 4'd6;
                4'd14: antilog_corr = 4'd4;
                4'd15: antilog_corr = 4'd2;
            endcase
        end
    endfunction

    // 4-bit unsigned saturating addition (clamps at 15)
    function [3:0] sat_add4;
        input [3:0] a;
        input [3:0] b;
        reg   [4:0] s;
        begin
            s = {1'b0, a} + {1'b0, b};
            sat_add4 = s[4] ? 4'd15 : s[3:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // 1. VGA Timing Generator (640x480 @ 60 Hz, 800x525 total) & Frame Control
    // -------------------------------------------------------------------------
    reg [9:0] h_cnt;
    reg [9:0] v_cnt;
    reg [8:0] frame_cnt;
    reg [7:0] frame_z;
    reg [1:0] auto_mode;

    wire h_last       = (h_cnt == 10'd799);
    wire v_last       = (v_cnt == 10'd524);
    wire video_active = (h_cnt < 10'd640) && (v_cnt < 10'd480);
    wire hsync_next   = ~((h_cnt >= 10'd656) && (h_cnt < 10'd752));
    wire vsync_next   = ~((v_cnt >= 10'd490) && (v_cnt < 10'd492));

    // Update frame state at start of V-Blank (44 scanlines before line 0 prep)
    wire frame_tick   = (v_cnt == 10'd480) && (h_cnt == 10'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            h_cnt     <= 10'd0;
            v_cnt     <= 10'd0;
            frame_cnt <= 9'd0;
            frame_z   <= 8'd0;
            auto_mode <= 2'd0;
        end else begin
            if (h_last) begin
                h_cnt <= 10'd0;
                v_cnt <= v_last ? 10'd0 : (v_cnt + 10'd1);
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end

            if (frame_tick) begin
                frame_cnt <= frame_cnt + 9'd1;
                frame_z   <= frame_z + (ui_in[5] ? 8'd4 : 8'd2);
                // Auto-cycle modes every 512 frames (~8.53 s @ 60 Hz)
                if (frame_cnt == 9'd511) begin
                    auto_mode <= (auto_mode == 2'd2) ? 2'd0 : (auto_mode + 2'd1);
                end
            end
        end
    end

    wire [1:0] active_mode = (ui_in[1:0] == 2'b11) ? auto_mode : ui_in[1:0];

    // -------------------------------------------------------------------------
    // 2. Dynamic Figure-8 Camera Sway (Zero-LUT Folded Triangle + Easing)
    // -------------------------------------------------------------------------
    // 1:2 Lissajous figure-8 locked to frame_cnt (static across visible frame)
    wire [7:0] sway_px = frame_cnt[7:0] + 8'd64;
    wire [7:0] sway_py = {frame_cnt[6:0], 1'b0} + 8'd64;

    wire [6:0] tri_ux  = sway_px[7] ? ~sway_px[6:0] : sway_px[6:0];
    wire [6:0] tri_uy  = sway_py[7] ? ~sway_py[6:0] : sway_py[6:0];

    wire       pos_x   = tri_ux[6];
    wire       pos_y   = tri_uy[6];
    wire [5:0] mag_x   = ease6(pos_x ? tri_ux[5:0] : ~tri_ux[5:0]);
    wire [5:0] mag_y0  = ease6(pos_y ? tri_uy[5:0] : ~tri_uy[5:0]);
    // Scale Y sway to 0.75x (0..47 px) to keep vertical framing balanced
    wire [5:0] mag_y   = mag_y0 - {2'b00, mag_y0[5:2]};

    // Vanishing point (cx: 258..382, cy: 193..287)
    wire [8:0] cx = ui_in[7] ? (pos_x ? (9'd320 + {3'b000, mag_x})
                                      : (9'd320 - {3'b000, mag_x}))
                             : 9'd320;
    wire [8:0] cy = ui_in[7] ? (pos_y ? (9'd240 + {3'b000, mag_y})
                                      : (9'd240 - {3'b000, mag_y}))
                             : 9'd240;

    // -------------------------------------------------------------------------
    // 3. H-Blank Engine: Bit-Serial 1/dy Divider, u_acc Pre-Step & dy Norm
    // -------------------------------------------------------------------------
    // Schedule during H-Blank (160 clocks, h_cnt = 640..799) for upcoming line:
    //   640      : Latch |dy|, sign, zero flag; init divider rem = 2, inv_dy = 0
    //   641..653 : 13-cycle restoring divider computes inv_dy = floor(16384 / dy_div)
    //   655      : Init u_acc = 0, div_rem = dy_abs_reg, ey_reg = 8
    //   656..663 : Normalize dy_abs_reg left into div_rem[8] & ey_reg
    //   656..664 : 9-cycle serial shift-sub computes u_acc = (-cx * inv_dy) mod 65536
    //   665      : Latch log2 fractional part log_fy into div_rem[5:0]
    //   0..639   : Active scanline increments u_acc <= u_acc + inv_dy each pixel
    wire [9:0] y_next         = v_last ? 10'd0 : (v_cnt + 10'd1);
    wire       dy_neg_next    = (y_next < {1'b0, cy});
    wire [9:0] dy_abs_next_10 = dy_neg_next ? ({1'b0, cy} - y_next)
                                            : (y_next - {1'b0, cy});
    wire [8:0] dy_abs_next    = dy_abs_next_10[8:0];

    reg  [8:0] dy_abs_reg;
    reg        dy_neg_reg;
    reg        dy_zero_reg;
    reg  [8:0] div_rem;
    reg [12:0] inv_dy;
    reg [15:0] u_acc;
    reg  [3:0] ey_reg;

    wire [8:0] div_d     = (dy_abs_reg < 9'd4) ? 9'd4 : dy_abs_reg;
    wire [9:0] div_trial = {div_rem, 1'b0};
    wire       div_ge    = (div_trial >= {1'b0, div_d});
    wire [9:0] div_diff  = div_trial - {1'b0, div_d};

    wire div_run   = (h_cnt >= 10'd641) && (h_cnt <= 10'd653);
    wire dy_norm   = (h_cnt >= 10'd656) && (h_cnt <= 10'd663);
    wire u_prep    = (h_cnt >= 10'd656) && (h_cnt <= 10'd664);
    wire log_latch = (h_cnt == 10'd665);

    // Select cx bit MSB-first (cx[8] down to cx[0]) during h_cnt = 656..664
    reg cx_bit;
    always @* begin
        case (h_cnt[3:0])
            4'd0:    cx_bit = cx[8]; // h_cnt = 656
            4'd1:    cx_bit = cx[7]; // h_cnt = 657
            4'd2:    cx_bit = cx[6]; // h_cnt = 658
            4'd3:    cx_bit = cx[5]; // h_cnt = 659
            4'd4:    cx_bit = cx[4]; // h_cnt = 660
            4'd5:    cx_bit = cx[3]; // h_cnt = 661
            4'd6:    cx_bit = cx[2]; // h_cnt = 662
            4'd7:    cx_bit = cx[1]; // h_cnt = 663
            4'd8:    cx_bit = cx[0]; // h_cnt = 664
            default: cx_bit = 1'b0;
        endcase
    end

    // Shared single 16-bit add/sub for both H-Blank u_acc prep and active stepping
    wire [15:0] u_lhs  = u_prep ? {u_acc[14:0], 1'b0} : u_acc;
    wire [15:0] u_rhs  = (u_prep && !cx_bit) ? 16'd0 : {3'b000, inv_dy};
    wire [15:0] u_next = u_prep ? (u_lhs - u_rhs) : (u_lhs + u_rhs);

    // Forward declaration of shared log2 fractional corrector output
    wire [5:0] log_out;

    always @(posedge clk) begin
        if (!rst_n) begin
            dy_abs_reg  <= 9'd240;
            dy_neg_reg  <= 1'b1;
            dy_zero_reg <= 1'b0;
            div_rem     <= 9'd58;
            inv_dy      <= 13'd68;
            u_acc       <= 16'd0;
            ey_reg      <= 4'd7;
        end else begin
            // Divider & dy-normalizer state machine
            if (h_cnt == 10'd640) begin
                dy_abs_reg  <= dy_abs_next;
                dy_neg_reg  <= dy_neg_next;
                dy_zero_reg <= (dy_abs_next == 9'd0);
                div_rem     <= 9'd2;
                inv_dy      <= 13'd0;
            end else if (div_run) begin
                div_rem <= div_ge ? div_diff[8:0] : div_trial[8:0];
                inv_dy  <= {inv_dy[11:0], div_ge};
            end else if (h_cnt == 10'd655) begin
                div_rem <= dy_abs_reg;
                ey_reg  <= 4'd8;
            end else if (dy_norm) begin
                if (!div_rem[8] && (ey_reg != 4'd0)) begin
                    div_rem <= {div_rem[7:0], 1'b0};
                    ey_reg  <= ey_reg - 4'd1;
                end
            end else if (log_latch) begin
                div_rem[5:0] <= log_out;
            end

            // Perspective U-coordinate accumulator
            if (h_cnt == 10'd655) begin
                u_acc <= 16'd0;
            end else if (u_prep || (h_cnt < 10'd640)) begin
                u_acc <= u_next;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Multiplier-Free 4-Walled Perspective Coordinate Generator
    // -------------------------------------------------------------------------
    wire       dx_neg    = (h_cnt < {1'b0, cx});
    wire [9:0] abs_dx_10 = dx_neg ? ({1'b0, cx} - h_cnt) : (h_cnt - {1'b0, cx});
    wire [8:0] abs_dx    = abs_dx_10[8:0];

    // Square corridor cross-section: |dx| > |dy| => Left/Right Wall, else Floor/Ceiling
    wire is_wall = (abs_dx > dy_abs_reg);

    // Leading-one priority normalizer on 9-bit abs_dx -> exponent ex[3:0] & frac fx[5:0]
    reg [3:0] ex;
    reg [5:0] fx;
    always @* begin
        if (abs_dx[8]) begin
            ex = 4'd8; fx = abs_dx[7:2];
        end else if (abs_dx[7]) begin
            ex = 4'd7; fx = abs_dx[6:1];
        end else if (abs_dx[6]) begin
            ex = 4'd6; fx = abs_dx[5:0];
        end else if (abs_dx[5]) begin
            ex = 4'd5; fx = {abs_dx[4:0], 1'b0};
        end else if (abs_dx[4]) begin
            ex = 4'd4; fx = {abs_dx[3:0], 2'b00};
        end else if (abs_dx[3]) begin
            ex = 4'd3; fx = {abs_dx[2:0], 3'b000};
        end else if (abs_dx[2]) begin
            ex = 4'd2; fx = {abs_dx[1:0], 4'b0000};
        end else if (abs_dx[1]) begin
            ex = 4'd1; fx = {abs_dx[0],   5'b00000};
        end else begin
            ex = 4'd0; fx = 6'd0;
        end
    end

    // Shared 6-bit log2(1 + f/64) corrector (time-multiplexed with dy at h_cnt==665)
    wire [5:0] log_in = log_latch ? div_rem[7:2] : fx;
    reg  [2:0] log_corr;
    always @* begin
        case (log_in[5:2])
            4'd0:  log_corr = {2'b00, log_in[1]};
            4'd1:  log_corr = 3'd2;
            4'd2:  log_corr = 3'd3;
            4'd3:  log_corr = 3'd4;
            4'd4:  log_corr = 3'd5;
            4'd5:  log_corr = 3'd5;
            4'd6:  log_corr = 3'd5;
            4'd7:  log_corr = 3'd6;
            4'd8:  log_corr = 3'd5;
            4'd9:  log_corr = 3'd5;
            4'd10: log_corr = 3'd5;
            4'd11: log_corr = 3'd4;
            4'd12: log_corr = 3'd4;
            4'd13: log_corr = 3'd3;
            4'd14: log_corr = 3'd2;
            4'd15: log_corr = (log_in[1:0] == 2'b11) ? 3'd0 : 3'd1;
        endcase
    end
    assign log_out = log_in + {3'b000, log_corr};

    // Wall depth Z_wall = (16384 / abs_dx) mod 256 via 9-bit antilog
    wire [5:0] log_fx      = log_out;
    wire [8:0] z_antilog_9 = 9'd256 - {1'b0, log_fx, 1'b0} - {5'd0, antilog_corr(log_fx[5:2])};
    reg  [7:0] z_wall;
    always @* begin
        case (ex)
            4'd8:    z_wall = {1'b0, z_antilog_9[8:2]};
            4'd7:    z_wall = z_antilog_9[8:1];
            4'd6:    z_wall = z_antilog_9[7:0];
            4'd5:    z_wall = {z_antilog_9[6:0], 1'b0};
            4'd4:    z_wall = {z_antilog_9[5:0], 2'b00};
            4'd3:    z_wall = {z_antilog_9[4:0], 3'b000};
            default: z_wall = 8'd0;
        endcase
    end

    // Wall vertical texture coord U_wall = 128 +/- 128 * (|dy| / |dx|) via log sub
    wire  [9:0] log_dx_10   = {ex, log_fx};
    wire  [9:0] log_dy_10   = {ey_reg, div_rem[5:0]};
    wire [10:0] log_diff_11 = {1'b0, log_dx_10} - {1'b0, log_dy_10};
    wire  [3:0] log_de      = log_diff_11[10] ? 4'd0 : log_diff_11[9:6];
    wire  [5:0] log_df      = log_diff_11[10] ? 6'd0 : log_diff_11[5:0];

    wire  [8:0] u_antilog_9 = 9'd256 - {1'b0, log_df, 1'b0} - {5'd0, antilog_corr(log_df[5:2])};
    wire  [7:0] u_antilog_8 = u_antilog_9[8:1]; // 64..128
    wire  [7:0] u_wall_mag  = (dy_zero_reg || log_de[3]) ? 8'd0 : (u_antilog_8 >> log_de[2:0]);
    wire  [7:0] u_wall_tex  = dy_neg_reg ? (8'd128 - u_wall_mag)
                                         : (u_wall_mag[7] ? 8'd255 : (8'd128 + u_wall_mag));

    // Floor/Ceiling horizontal texture coord from modular u_acc (clamped at +/-16384)
    reg [7:0] u_fc_tex;
    always @* begin
        case (u_acc[15:14])
            2'b01:   u_fc_tex = 8'd255;
            2'b10:   u_fc_tex = 8'd0;
            default: u_fc_tex = {~u_acc[15], u_acc[13:7]};
        endcase
    end

    // Final unified perspective texture coordinates (u_tex, v_tex) across all 4 walls
    wire [7:0] u_tex   = is_wall ? u_wall_tex : u_fc_tex;
    wire [7:0] z_depth = is_wall ? z_wall     : inv_dy[7:0];
    wire [7:0] v_tex   = z_depth + frame_z;

    // -------------------------------------------------------------------------
    // 5. Frame-Synced Audio Synth (4-Chord Arp + Sub-Bass + Bytebeat + DS-DAC)
    // -------------------------------------------------------------------------
    // Audio sample tick fires once per scanline on HSYNC edge (~31.469 kHz)
    wire audio_tick = (h_cnt == 10'd656);

    reg [13:0] arp_phase;
    reg [13:0] bass_phase;
    reg [11:0] bt_cnt;
    reg  [7:0] dsdac_acc;
    reg        audio_out;

    // Musical clock locked to frame_cnt and turbo speed (ui_in[5])
    // Normal: 112.5 BPM (8 frames/16th note, 2 full 4-note arps per chord)
    // Turbo : 225.0 BPM (4 frames/16th note)
    wire [1:0] arp_step   = ui_in[5] ? frame_cnt[3:2] : frame_cnt[4:3];
    wire [1:0] chord_idx  = ui_in[5] ? frame_cnt[6:5] : frame_cnt[7:6];
    wire [3:0] beat_phase = ui_in[5] ? frame_cnt[3:0] : frame_cnt[4:1];
    wire [3:0] beat_env   = 4'd15 - beat_phase;
    wire [3:0] arp_env    = ui_in[5] ? ~{frame_cnt[1:0], 2'b00}
                                     : ~{frame_cnt[2:0], 1'b0};

    // 16-entry Synthwave Minor Progression LUT (Am - F - C - G) @ 31.469 kHz
    reg [8:0] arp_inc;
    always @* begin
        case ({chord_idx, arp_step})
            // Am: A3, C4, E4, A4
            4'b00_00: arp_inc = 9'd115;
            4'b00_01: arp_inc = 9'd136;
            4'b00_10: arp_inc = 9'd172;
            4'b00_11: arp_inc = 9'd229;
            // F : F3, A3, C4, F4
            4'b01_00: arp_inc = 9'd91;
            4'b01_01: arp_inc = 9'd115;
            4'b01_10: arp_inc = 9'd136;
            4'b01_11: arp_inc = 9'd182;
            // C : C4, E4, G4, C5
            4'b10_00: arp_inc = 9'd136;
            4'b10_01: arp_inc = 9'd172;
            4'b10_10: arp_inc = 9'd204;
            4'b10_11: arp_inc = 9'd272;
            // G : G3, B3, D4, G4
            4'b11_00: arp_inc = 9'd102;
            4'b11_01: arp_inc = 9'd129;
            4'b11_10: arp_inc = 9'd153;
            4'b11_11: arp_inc = 9'd204;
        endcase
    end

    // Sub-bass root notes (A1, F1, C2, G1) clocked every 2nd scanline (~15.73 kHz)
    reg [6:0] bass_inc;
    always @* begin
        case (chord_idx)
            2'b00: bass_inc = 7'd57;
            2'b01: bass_inc = 7'd45;
            2'b10: bass_inc = 7'd68;
            2'b11: bass_inc = 7'd51;
        endcase
    end

    // Multiplier-free Bytebeat rhythm (@ ~7.87 kHz from bt_cnt[11:2])
    wire [9:0] bt           = bt_cnt[11:2];
    wire [4:0] bytebeat_raw = (bt[4:0] & bt[9:5]) ^ (bt[7:3] & bt[6:2]);
    wire [4:0] perc_wave    = (beat_phase[2:0] == 3'd0) ? bytebeat_raw
                                                        : {2'b00, bytebeat_raw[4:2]};

    // Voice mixing: 25% pulse arp (enveloped) + sawtooth sub-bass + Bytebeat
    wire [5:0] arp_wave     = (arp_phase[13:12] == 2'b00) ? {arp_env, 2'b00} : 6'd0;
    wire [7:0] audio_mix    = {2'b00, arp_wave}
                            + {1'b0, bass_phase[13:8], 1'b0}
                            + {3'b000, perc_wave};
    wire [7:0] audio_sample = ui_in[6] ? 8'd0 : audio_mix;

    // 1st-order Delta-Sigma DAC running at full 25.175 MHz (~600x oversampling)
    wire [8:0] dsdac_next   = {1'b0, dsdac_acc} + {1'b0, audio_sample};

    always @(posedge clk) begin
        if (!rst_n) begin
            arp_phase  <= 14'd0;
            bass_phase <= 14'd0;
            bt_cnt     <= 12'd0;
            dsdac_acc  <= 8'd0;
            audio_out  <= 1'b0;
        end else begin
            if (audio_tick) begin
                arp_phase <= arp_phase + {5'd0, arp_inc};
                bt_cnt    <= bt_cnt + 12'd1;
                if (!bt_cnt[0]) begin
                    bass_phase <= bass_phase + {7'd0, bass_inc};
                end
            end
            dsdac_acc <= dsdac_next[7:0];
            audio_out <= ui_in[6] ? 1'b0 : dsdac_next[8];
        end
    end

    // -------------------------------------------------------------------------
    // 6. Procedural Texture Shaders, Inverse-Z Fog, Corner AO & Horizon Core
    // -------------------------------------------------------------------------
    // Mode 00: Neon Grid + Checkerboard
    wire       m0_grid    = (u_tex[4:0] < 5'd3) || (v_tex[4:0] < 5'd3);
    wire       m0_check   = u_tex[5] ^ v_tex[5];
    wire [3:0] m0_luma    = m0_grid ? 4'd15 : (m0_check ? 4'd10 : 4'd5);
    wire       m0_accent  = m0_grid ? 1'b1  : (is_wall ? ~m0_check : 1'b0);

    // Mode 01: Cyber Brick (Walls) + Classic XOR Tunnel (Floor/Ceiling)
    wire [7:0] xor_uv     = u_tex ^ v_tex;
    wire [7:0] v_brick    = v_tex + (u_tex[5] ? 8'd32 : 8'd0);
    wire       m1_mortar  = (u_tex[4:0] < 5'd4) || (v_brick[5:0] < 6'd4);
    wire [3:0] m1_luma    = is_wall ? (m1_mortar ? 4'd15 : (4'd4 + {1'b0, xor_uv[7:5]}))
                                    : xor_uv[7:4];
    wire       m1_accent  = is_wall ? m1_mortar : (xor_uv[6] ^ xor_uv[5]);

    // Mode 10: Plasma Warp Rings (Dual Counter-Rotating Triangle Waves + Rings)
    wire [5:0] p_ph1      = v_tex[6:1] + u_tex[6:1];
    wire [5:0] p_ph2      = v_tex[5:0] - u_tex[6:1] + frame_cnt[5:0];
    wire [4:0] p_w1       = p_ph1[5] ? ~p_ph1[4:0] : p_ph1[4:0];
    wire [4:0] p_w2       = p_ph2[5] ? ~p_ph2[4:0] : p_ph2[4:0];
    wire [5:0] p_sum      = {1'b0, p_w1} + {1'b0, p_w2};
    wire [3:0] p_fold     = p_sum[5] ? ~p_sum[4:1] : p_sum[4:1];
    wire       m2_ring    = (v_tex[5:2] == 4'd0);
    wire [3:0] m2_luma    = m2_ring ? 4'd15 : p_fold;
    wire       m2_accent  = p_sum[5] ^ m2_ring;

    reg  [3:0] tex_luma;
    reg        tex_accent;
    always @* begin
        case (active_mode)
            2'b00: begin tex_luma = m0_luma; tex_accent = m0_accent; end
            2'b01: begin tex_luma = m1_luma; tex_accent = m1_accent; end
            default: begin tex_luma = m2_luma; tex_accent = m2_accent; end
        endcase
    end

    // Inverse-Z distance fog using Chebyshev distance dist_max = max(|dx|, |dy|)
    wire [8:0] dist_max   = is_wall ? abs_dx     : dy_abs_reg;
    wire [8:0] dist_min   = is_wall ? dy_abs_reg : abs_dx;
    wire [9:0] dist_boost = {1'b0, dist_max} + {3'b000, dist_max[8:2]};
    wire [3:0] bright4    = (dist_boost[9:8] != 2'b00) ? 4'd15 : dist_boost[7:4];

    // Perspective corner ambient occlusion + subtle directional wall shading
    wire       corner_ao  = (u_tex[7:3] == 5'd0) || (u_tex[7:3] == 5'd31);
    wire [4:0] att_raw    = {1'b0, (4'd15 - bright4)}
                          + (corner_ao ? 5'd3 : 5'd0)
                          + (is_wall   ? 5'd1 : 5'd0);
    wire [3:0] fog_att    = att_raw[4] ? 4'd15 : att_raw[3:0];
    wire [3:0] shade      = (tex_luma > fog_att) ? (tex_luma - fog_att) : 4'd0;

    // Beat-synced glowing vanishing-point core (octagonal Euclidean approx)
    wire [9:0] dist_oct   = {1'b0, dist_max} + {2'b00, dist_min[8:1]};
    wire [5:0] core_rad   = 6'd24 + {3'b000, beat_env[3:1]};
    wire [5:0] core_diff  = core_rad - dist_oct[5:0];
    wire [3:0] glow4      = (dist_oct < {4'd0, core_rad})
                          ? ((core_diff[5:4] != 2'b00) ? 4'd15 : core_diff[3:0])
                          : 4'd0;

    // -------------------------------------------------------------------------
    // 7. 4-Palette Colorizer -> Internal RGB444
    // -------------------------------------------------------------------------
    wire [3:0] sh_half    = {1'b0, shade[3:1]};
    wire [3:0] sh_qtr     = {2'b00, shade[3:2]};
    wire [3:0] sh_3qtr    = shade - sh_qtr;
    wire [3:0] gl_half    = {1'b0, glow4[3:1]};

    reg [3:0] r4, g4, b4;
    always @* begin
        case (ui_in[3:2])
            2'b00: begin
                // Synthwave Magenta / Cyan + Sunset Pink-White Core
                if (tex_accent) begin
                    r4 = sat_add4(sh_qtr,  glow4);
                    g4 = sat_add4(shade,   gl_half);
                    b4 = sat_add4(shade,   glow4);
                end else begin
                    r4 = sat_add4(is_wall ? sh_3qtr : shade, glow4);
                    g4 = sat_add4(sh_qtr,  gl_half);
                    b4 = sat_add4(shade,   glow4);
                end
            end
            2'b01: begin
                // Matrix Phosphor Green + Mint-White Core
                if (tex_accent) begin
                    r4 = sat_add4(sh_half, gl_half);
                    g4 = sat_add4(shade,   glow4);
                    b4 = sat_add4(sh_half, gl_half);
                end else begin
                    r4 = sat_add4(4'd0,    gl_half);
                    g4 = sat_add4(shade,   glow4);
                    b4 = sat_add4(is_wall ? 4'd0 : sh_qtr, gl_half);
                end
            end
            2'b10: begin
                // Amber CRT Monochrome + Incandescent Core
                if (tex_accent) begin
                    r4 = sat_add4(shade,   glow4);
                    g4 = sat_add4(sh_3qtr, glow4);
                    b4 = sat_add4(sh_qtr,  gl_half);
                end else begin
                    r4 = sat_add4(shade,   glow4);
                    g4 = sat_add4(sh_half + {3'b000, shade[3]}, glow4);
                    b4 = sat_add4(4'd0,    gl_half);
                end
            end
            default: begin
                // Ice / Fire Dual-Temperature + Solar Gold Core
                if (tex_accent) begin
                    r4 = sat_add4(shade,   glow4);
                    g4 = sat_add4(sh_half, glow4);
                    b4 = sat_add4(4'd0,    gl_half);
                end else begin
                    r4 = sat_add4(sh_qtr,  glow4);
                    g4 = sat_add4(sh_3qtr, glow4);
                    b4 = sat_add4(shade,   gl_half);
                end
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // 8. Ordered 4x4 Bayer Dithering (RGB444 -> RGB222, Zero ROM) & VGA Output
    // -------------------------------------------------------------------------
    // Canonical 4x4 Bayer threshold (0..15) via 2-XOR bit interleaving
    wire [3:0] bayer4 = {v_cnt[0] ^ h_cnt[0], v_cnt[0], v_cnt[1] ^ h_cnt[1], v_cnt[1]};

    // Exact 0..15 -> 0..48 scaling + 4-bit Bayer threshold (max 48 + 15 = 63, no overflow)
    wire [5:0] r_dith = {1'b0, r4, 1'b0} + {2'b00, r4} + {4'b0000, r4[3:2]} + {2'b00, bayer4};
    wire [5:0] g_dith = {1'b0, g4, 1'b0} + {2'b00, g4} + {4'b0000, g4[3:2]} + {2'b00, bayer4};
    wire [5:0] b_dith = {1'b0, b4, 1'b0} + {2'b00, b4} + {4'b0000, b4[3:2]} + {2'b00, bayer4};

    wire [1:0] r_pre  = ui_in[4] ? r_dith[5:4] : r4[3:2];
    wire [1:0] g_pre  = ui_in[4] ? g_dith[5:4] : g4[3:2];
    wire [1:0] b_pre  = ui_in[4] ? b_dith[5:4] : b4[3:2];

    // Registered glitch-free Tiny VGA outputs (strictly zeroed during blanking)
    reg [1:0] r_out;
    reg [1:0] g_out;
    reg [1:0] b_out;
    reg       hsync;
    reg       vsync;

    always @(posedge clk) begin
        if (!rst_n) begin
            r_out <= 2'b00;
            g_out <= 2'b00;
            b_out <= 2'b00;
            hsync <= 1'b1;
            vsync <= 1'b1;
        end else begin
            r_out <= video_active ? r_pre : 2'b00;
            g_out <= video_active ? g_pre : 2'b00;
            b_out <= video_active ? b_pre : 2'b00;
            hsync <= hsync_next;
            vsync <= vsync_next;
        end
    end

    // -------------------------------------------------------------------------
    // 9. Exact TinyTapeout Pin Mapping & Lint Tie-Off
    // -------------------------------------------------------------------------
    assign uo_out  = {hsync, b_out[0], g_out[0], r_out[0], vsync, b_out[1], g_out[1], r_out[1]};
    assign uio_oe  = 8'b1000_0000;
    assign uio_out = {audio_out, 7'b000_0000};

    // Cleanly sink all unused inputs and intermediate bit slices (zero Verilator/OpenLane warnings)
    wire _unused = &{
        ena,
        uio_in,
        dy_abs_next_10[9],
        div_diff[9],
        abs_dx_10[9],
        u_antilog_9[0],
        xor_uv[3:0],
        v_brick[7:6],
        p_sum[0],
        dist_boost[3:0],
        dist_min[0],
        beat_env[0],
        r_dith[3:0],
        g_dith[3:0],
        b_dith[3:0],
        1'b0
    };

endmodule

`default_nettype wire