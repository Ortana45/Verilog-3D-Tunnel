`default_nettype none

// =============================================================================
// TinyTapeout 1x1 Tile (v3.1): Real-Time 60 FPS 3D Tunnel + Bayer + Synth
// - Smooth 4-walled 3D perspective (exact H-Blank 1/dy + monotonic wall interp)
// - 320x240 perspective core + full 640x480 4x4 ordered Bayer dithering
// - Zero SRAM, zero multipliers (*), zero combinational dividers (/ or %)
// - Frame-synced Am-F-C-G arpeggio + sub-bass + Bytebeat via 25 MHz DS-DAC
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
    // 1. VGA Timing (640x480 @ 60 Hz, 800x525 total) & Frame Control
    // -------------------------------------------------------------------------
    reg [9:0] h_cnt;
    reg [9:0] v_cnt;
    reg [8:0] frame_cnt;
    reg [6:0] frame_z; // Even texel scroll counter ({frame_z, 1'b0})

    wire h_last       = (h_cnt == 10'd799);
    wire v_last       = (v_cnt == 10'd524);
    wire video_active = (h_cnt < 10'd640) && (v_cnt < 10'd480);
    wire hsync_next   = ~((h_cnt >= 10'd656) && (h_cnt < 10'd752));
    wire vsync_next   = ~((v_cnt >= 10'd490) && (v_cnt < 10'd492));
    wire frame_tick   = (v_cnt == 10'd480) && (h_cnt == 10'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            h_cnt     <= 10'd0;
            v_cnt     <= 10'd0;
            frame_cnt <= 9'd0;
            frame_z   <= 7'd0;
        end else begin
            if (h_last) begin
                h_cnt <= 10'd0;
                v_cnt <= v_last ? 10'd0 : (v_cnt + 10'd1);
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end

            if (frame_tick) begin
                frame_cnt <= frame_cnt + 9'd1;
                frame_z   <= frame_z + (ui_in[5] ? 7'd2 : 7'd1);
            end
        end
    end

    // Auto-cycle modes every ~4.3-8.5 s when ui_in[1:0] == 2'b11
    wire [1:0] auto_m      = (frame_cnt[8:7] == 2'b11) ? 2'b00 : frame_cnt[8:7];
    wire [1:0] active_mode = (ui_in[1:0] == 2'b11) ? auto_m : ui_in[1:0];

    // -------------------------------------------------------------------------
    // 2. Zero-LUT Figure-8 Camera Sway (320x240 space)
    // -------------------------------------------------------------------------
    wire [5:0] tx = frame_cnt[6] ? ~frame_cnt[5:0] : frame_cnt[5:0]; // 0..63
    wire [4:0] ty = frame_cnt[5] ? ~frame_cnt[4:0] : frame_cnt[4:0]; // 0..31 (2x freq)
    wire [7:0] cx = ui_in[7] ? {2'b10, tx} : 8'd160;                 // 128..191 (zero adder)
    wire [7:0] cy = ui_in[7] ? (8'd104 + {3'b000, ty}) : 8'd120;     // 104..135

    // -------------------------------------------------------------------------
    // 3. H-Blank Bit-Serial 1/dy Divider & Modular 14-bit u_acc Stepper
    // -------------------------------------------------------------------------
    wire [9:0] v_next        = v_last ? 10'd0 : (v_cnt + 10'd1);
    wire [8:0] y_next_9      = v_next[9:1];
    wire       dy_neg_next   = (y_next_9 < {1'b0, cy});
    wire [8:0] dy_abs_next_9 = dy_neg_next ? ({1'b0, cy} - y_next_9)
                                           : (y_next_9 - {1'b0, cy});
    wire [7:0] dy_abs_next   = dy_abs_next_9[7:0];

    reg  [7:0] dy_abs_reg;
    reg        dy_neg_reg;
    reg  [7:0] div_rem;
    reg  [9:0] inv_dy;  // floor(4096 / dy_div), dy_div >= 8 -> max 512
    reg [13:0] u_acc;   // 14-bit modular accumulator (mod 16384)

    wire [7:0] div_d     = (dy_abs_reg < 8'd8) ? 8'd8 : dy_abs_reg;
    wire [8:0] div_trial = {div_rem, 1'b0};
    wire       div_ge    = (div_trial >= {1'b0, div_d});
    wire [8:0] div_diff  = div_trial - {1'b0, div_d};

    wire div_run = (h_cnt >= 10'd641) && (h_cnt <= 10'd650); // 10-cycle restoring div
    wire u_prep  = (h_cnt >= 10'd656) && (h_cnt <= 10'd663); // 8-cycle -cx * inv_dy

    // Select cx[7]..cx[0] during h_cnt = 656..663
    reg cx_bit;
    always @* begin
        case (h_cnt[2:0])
            3'd0: cx_bit = cx[7];
            3'd1: cx_bit = cx[6];
            3'd2: cx_bit = cx[5];
            3'd3: cx_bit = cx[4];
            3'd4: cx_bit = cx[3];
            3'd5: cx_bit = cx[2];
            3'd6: cx_bit = cx[1];
            3'd7: cx_bit = cx[0];
        endcase
    end

    // Shared single 14-bit add/sub for H-Blank prep and active pixel stepping
    wire [13:0] u_lhs  = u_prep ? {u_acc[12:0], 1'b0} : u_acc;
    wire [13:0] u_rhs  = (u_prep && !cx_bit) ? 14'd0 : {4'b0000, inv_dy};
    wire [13:0] u_next = u_prep ? (u_lhs - u_rhs) : (u_lhs + u_rhs);

    always @(posedge clk) begin
        if (!rst_n) begin
            dy_abs_reg <= 8'd120;
            dy_neg_reg <= 1'b1;
            div_rem    <= 8'd0;
            inv_dy     <= 10'd34;
            u_acc      <= 14'd0;
        end else begin
            if (h_cnt == 10'd640) begin
                dy_abs_reg <= dy_abs_next;
                dy_neg_reg <= dy_neg_next;
                div_rem    <= 8'd4; // Start at 4096 >> 10 for 10-cycle div (div_d >= 8)
                inv_dy     <= 10'd0;
            end else if (div_run) begin
                div_rem <= div_ge ? div_diff[7:0] : div_trial[7:0];
                inv_dy  <= {inv_dy[8:0], div_ge};
            end

            if (h_cnt == 10'd655) begin
                u_acc <= 14'd0;
            end else if (u_prep || ((h_cnt < 10'd640) && h_cnt[0])) begin
                u_acc <= u_next;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Smooth 4-Walled Perspective Engine (Monotonic Wall Interp, Zero Mult)
    // -------------------------------------------------------------------------
    wire [8:0] x_pos    = h_cnt[9:1]; // 0..319
    wire       dx_neg   = (x_pos < {1'b0, cx});
    wire [8:0] abs_dx_9 = dx_neg ? ({1'b0, cx} - x_pos) : (x_pos - {1'b0, cx});
    wire [7:0] abs_dx   = abs_dx_9[7:0];
    wire       is_wall  = (abs_dx > dy_abs_reg);

    // Priority normalize 8-bit abs_dx -> ex[2:0], 4-bit mx[3:0], 2-bit mx_lo[1:0]
    reg [2:0] ex;
    reg [3:0] mx;
    reg [1:0] mx_lo;
    always @* begin
        if (abs_dx[7]) begin
            ex = 3'd7; mx = abs_dx[6:3]; mx_lo = abs_dx[2:1];
        end else if (abs_dx[6]) begin
            ex = 3'd6; mx = abs_dx[5:2]; mx_lo = abs_dx[1:0];
        end else if (abs_dx[5]) begin
            ex = 3'd5; mx = abs_dx[4:1]; mx_lo = {abs_dx[0], 1'b0};
        end else if (abs_dx[4]) begin
            ex = 3'd4; mx = abs_dx[3:0]; mx_lo = 2'd0;
        end else if (abs_dx[3]) begin
            ex = 3'd3; mx = {abs_dx[2:0], 1'b0}; mx_lo = 2'd0;
        end else if (abs_dx[2]) begin
            ex = 3'd2; mx = {abs_dx[1:0], 2'b00}; mx_lo = 2'd0;
        end else begin
            ex = 3'd1; mx = 4'd0; mx_lo = 2'd0;
        end
    end

    // 16-entry x 7-bit mantissa reciprocal LUT: round(128 / (1 + mx/16)) -> 66..127
    reg [6:0] recip7;
    always @* begin
        case (mx)
            4'd0:  recip7 = 7'd127;
            4'd1:  recip7 = 7'd120;
            4'd2:  recip7 = 7'd114;
            4'd3:  recip7 = 7'd108;
            4'd4:  recip7 = 7'd102;
            4'd5:  recip7 = 7'd98;
            4'd6:  recip7 = 7'd93;
            4'd7:  recip7 = 7'd89;
            4'd8:  recip7 = 7'd85;
            4'd9:  recip7 = 7'd82;
            4'd10: recip7 = 7'd79;
            4'd11: recip7 = 7'd76;
            4'd12: recip7 = 7'd73;
            4'd13: recip7 = 7'd71;
            4'd14: recip7 = 7'd68;
            4'd15: recip7 = 7'd66;
        endcase
    end

    // Monotonic per-pixel linear interpolation (strictly 65..127; r_smooth[6] == 1)
    wire [2:0] r_interp = (mx[3:2] == 2'b00) ? {mx_lo, 1'b0}
                        : (mx[3:2] == 2'b11) ? {2'b00, mx_lo[1]}
                                             : {1'b0, mx_lo};
    wire [6:0] r_smooth = recip7 - {4'd0, r_interp};

    // Wall depth z_wall = (8192 / abs_dx) mod 256, plus shifted dy for u_wall
    reg [7:0] z_wall;
    reg [7:0] dy_s;
    always @* begin
        case (ex)
            3'd7:    begin z_wall = {2'b00, r_smooth[6:1]};  dy_s = dy_abs_reg; end
            3'd6:    begin z_wall = {1'b0, r_smooth};        dy_s = {dy_abs_reg[6:0], 1'b0}; end
            3'd5:    begin z_wall = {r_smooth, 1'b0};        dy_s = {dy_abs_reg[5:0], 2'b00}; end
            3'd4:    begin z_wall = {r_smooth[5:0], 2'b00};  dy_s = {dy_abs_reg[4:0], 3'b000}; end
            3'd3:    begin z_wall = {r_smooth[4:0], 3'b000}; dy_s = {dy_abs_reg[3:0], 4'b0000}; end
            default: begin z_wall = 8'd0;                    dy_s = 8'd0; end
        endcase
    end

    // Balanced compact 4-tap shift-add wall vertical projection: dy_s * (r_smooth / 128)
    wire [4:0] uw_t0      = (r_smooth[3] ? {1'b0, dy_s[7:4]} : 5'd0)
                          + (r_smooth[2] ? {2'b00, dy_s[7:5]} : 5'd0);
    wire [6:0] uw_t1      = (r_smooth[5] ? {1'b0, dy_s[7:2]} : 7'd0)
                          + (r_smooth[4] ? {2'b00, dy_s[7:3]} : 7'd0);
    wire [6:0] uw_lo      = uw_t1 + {2'b00, uw_t0};
    wire [7:0] u_wall_raw = {1'b0, dy_s[7:1]} + {1'b0, uw_lo};
    wire [7:0] u_wall_mag = u_wall_raw[7] ? 8'd127 : u_wall_raw;
    wire [7:0] u_wall_tex = dy_neg_reg ? (8'd128 - u_wall_mag) : (8'd128 + u_wall_mag);

    // Floor/Ceiling u_fc_tex from modular 14-bit u_acc (clamped at +/-4096)
    reg [7:0] u_fc_tex;
    always @* begin
        case (u_acc[13:12])
            2'b01:   u_fc_tex = 8'd255;
            2'b10:   u_fc_tex = 8'd0;
            default: u_fc_tex = {~u_acc[13], u_acc[11:5]};
        endcase
    end

    wire [7:0] u_tex   = is_wall ? u_wall_tex : u_fc_tex;
    wire [7:0] z_depth = is_wall ? z_wall     : {inv_dy[6:0], 1'b0};
    wire [7:0] v_tex   = z_depth + {frame_z, 1'b0};

    // -------------------------------------------------------------------------
    // 5. Compact Frame-Synced Audio Synth + 25 MHz 1st-Order Delta-Sigma DAC
    // -------------------------------------------------------------------------
    wire audio_tick = (h_cnt == 10'd656); // ~31.469 kHz

    reg [10:0] arp_phase;  // Clocked @ 7.867 kHz (every 4th scanline)
    reg  [7:0] bass_phase; // Clocked @ 983 Hz    (every 32nd scanline)
    reg  [5:0] bt_cnt;     // Prescaler + Bytebeat counter
    reg  [4:0] dsdac_acc;  // 5-bit Delta-Sigma accumulator @ 25.175 MHz
    reg        audio_out;

    wire [1:0] arp_step   = ui_in[5] ? frame_cnt[3:2] : frame_cnt[4:3];
    wire [1:0] chord_idx  = ui_in[5] ? frame_cnt[6:5] : frame_cnt[7:6];
    wire [3:0] beat_phase = ui_in[5] ? frame_cnt[3:0] : frame_cnt[4:1];
    wire [3:0] beat_env   = 4'd15 - beat_phase;
    wire [3:0] arp_env    = ui_in[5] ? ~{frame_cnt[1:0], 2'b00}
                                     : ~{frame_cnt[2:0], 1'b0};

    // 16-entry Am-F-C-G Arpeggio Note LUT @ 7.867 kHz (11-bit phase)
    reg [7:0] arp_inc;
    always @* begin
        case ({chord_idx, arp_step})
            4'b00_00: arp_inc = 8'd57;  // A3
            4'b00_01: arp_inc = 8'd68;  // C4
            4'b00_10: arp_inc = 8'd86;  // E4
            4'b00_11: arp_inc = 8'd115; // A4
            4'b01_00: arp_inc = 8'd45;  // F3
            4'b01_01: arp_inc = 8'd57;  // A3
            4'b01_10: arp_inc = 8'd68;  // C4
            4'b01_11: arp_inc = 8'd91;  // F4
            4'b10_00: arp_inc = 8'd68;  // C4
            4'b10_01: arp_inc = 8'd86;  // E4
            4'b10_10: arp_inc = 8'd102; // G4
            4'b10_11: arp_inc = 8'd136; // C5
            4'b11_00: arp_inc = 8'd51;  // G3
            4'b11_01: arp_inc = 8'd64;  // B3
            4'b11_10: arp_inc = 8'd76;  // D4
            4'b11_11: arp_inc = 8'd102; // G4
        endcase
    end

    // Sub-bass root notes (A1, F1, C2, G1) @ 983 Hz (8-bit phase)
    reg [4:0] bass_inc;
    always @* begin
        case (chord_idx)
            2'b00: bass_inc = 5'd14;
            2'b01: bass_inc = 5'd11;
            2'b10: bass_inc = 5'd17;
            2'b11: bass_inc = 5'd13;
        endcase
    end

    // 5-bit audio mix: enveloped 25% pulse arp + saw bass + Bytebeat percussion
    wire [3:0] arp_v        = (arp_phase[10:9] == 2'b00) ? arp_env : 4'd0;
    wire [3:0] bass_v       = bass_phase[7:4];
    wire [2:0] bb_v         = (beat_phase[2:0] == 3'd0)
                            ? ((bt_cnt[4:2] & {frame_cnt[0], bt_cnt[5:4]}) ^ bt_cnt[5:3])
                            : 3'd0;
    wire [4:0] audio_sample = ui_in[6] ? 5'd0
                            : ({1'b0, arp_v} + {1'b0, bass_v} + {2'b00, bb_v});
    wire [5:0] dsdac_next   = {1'b0, dsdac_acc} + {1'b0, audio_sample};

    always @(posedge clk) begin
        if (!rst_n) begin
            arp_phase  <= 11'd0;
            bass_phase <= 8'd0;
            bt_cnt     <= 6'd0;
            dsdac_acc  <= 5'd0;
            audio_out  <= 1'b0;
        end else begin
            if (audio_tick) begin
                bt_cnt <= bt_cnt + 6'd1;
                if (bt_cnt[1:0] == 2'b00) begin
                    arp_phase <= arp_phase + {3'd0, arp_inc};
                end
                if (bt_cnt[4:0] == 5'd0) begin
                    bass_phase <= bass_phase + {3'd0, bass_inc};
                end
            end
            dsdac_acc <= dsdac_next[4:0];
            audio_out <= ui_in[6] ? 1'b0 : dsdac_next[5];
        end
    end

    // -------------------------------------------------------------------------
    // 6. Procedural Textures, Inverse-Z Fog, Corner AO & Beat-Synced Core
    // -------------------------------------------------------------------------
    // Mode 00: Neon Grid + Checkerboard
    wire       m0_grid   = (u_tex[4:0] < 5'd3) || (v_tex[4:0] < 5'd3);
    wire       m0_check  = u_tex[5] ^ v_tex[5];
    wire [3:0] m0_luma   = m0_grid ? 4'd15 : (m0_check ? 4'd10 : 4'd5);
    wire       m0_accent = m0_grid ? 1'b1  : (is_wall ? ~m0_check : 1'b0);

    // Mode 01: Cyber Brick (Walls) + XOR Tunnel (Floor/Ceiling)
    wire [7:0] xor_uv    = u_tex ^ v_tex;
    wire [5:0] v_brick   = {v_tex[5] ^ u_tex[5], v_tex[4:0]};
    wire       m1_mortar = (u_tex[4:0] < 5'd4) || (v_brick < 6'd4);
    wire [3:0] m1_luma   = is_wall ? (m1_mortar ? 4'd15 : {1'b1, xor_uv[7:5]})
                                   : xor_uv[7:4];
    wire       m1_accent = is_wall ? m1_mortar : (xor_uv[6] ^ xor_uv[5]);

    // Mode 10: Plasma Warp Rings
    wire [5:0] p_ph1     = v_tex[6:1] + u_tex[6:1];
    wire [5:0] p_ph2     = v_tex[5:0] - u_tex[6:1];
    wire [4:0] p_w1      = p_ph1[5] ? ~p_ph1[4:0] : p_ph1[4:0];
    wire [4:0] p_w2      = p_ph2[5] ? ~p_ph2[4:0] : p_ph2[4:0];
    wire [5:0] p_sum     = {1'b0, p_w1} + {1'b0, p_w2};
    wire [3:0] p_fold    = p_sum[5] ? ~p_sum[4:1] : p_sum[4:1];
    wire       m2_ring   = (v_tex[5:2] == 4'd0);
    wire [3:0] m2_luma   = m2_ring ? 4'd15 : p_fold;
    wire       m2_accent = p_sum[5] ^ m2_ring;

    reg [3:0] tex_luma;
    reg       tex_accent;
    always @* begin
        case (active_mode)
            2'b00:   begin tex_luma = m0_luma; tex_accent = m0_accent; end
            2'b01:   begin tex_luma = m1_luma; tex_accent = m1_accent; end
            default: begin tex_luma = m2_luma; tex_accent = m2_accent; end
        endcase
    end

    // Zero-adder inverse-Z distance fog & corner ambient occlusion
    wire [7:0] dist_max  = is_wall ? abs_dx : dy_abs_reg;
    wire [3:0] bright4   = (|dist_max[7:6]) ? 4'd15 : dist_max[5:2];
    wire       corner_ao = (u_tex[7:3] == 5'd0) || (u_tex[7:3] == 5'd31);
    wire [3:0] luma_ao   = corner_ao ? {1'b0, tex_luma[3:1]} : tex_luma;
    wire [3:0] fog_att   = 4'd15 - bright4;
    wire [3:0] shade     = (luma_ao > fog_att) ? (luma_ao - fog_att) : 4'd0;

    // Widened beat-synced glowing horizon core (merges cleanly with tunnel fog)
    wire [4:0] core_rad  = 5'd16 + {2'b00, beat_env[3:1]};
    wire [4:0] core_diff = core_rad - dist_max[4:0];
    wire [3:0] glow4     = (dist_max < {3'b000, core_rad})
                         ? (core_diff[4] ? 4'd15 : core_diff[3:0])
                         : 4'd0;

    // -------------------------------------------------------------------------
    // 7. Compact 4-Palette Colorizer (Single Shared Saturating Glow Add)
    // -------------------------------------------------------------------------
    wire [3:0] sh_half = {1'b0, shade[3:1]};
    wire [3:0] sh_qtr  = {2'b00, shade[3:2]};
    wire [3:0] gl_half = {1'b0, glow4[3:1]};

    reg [3:0] rb, gb, bb;
    reg [3:0] gr, gg, gb_glow;
    always @* begin
        case (ui_in[3:2])
            2'b00: begin // Synthwave Magenta / Cyan
                rb = tex_accent ? sh_qtr : (is_wall ? sh_half : shade);
                gb = tex_accent ? shade  : sh_qtr;
                bb = shade;
                gr = glow4; gg = gl_half; gb_glow = glow4;
            end
            2'b01: begin // Matrix Phosphor Green
                rb = tex_accent ? sh_half : 4'd0;
                gb = shade;
                bb = tex_accent ? sh_half : (is_wall ? 4'd0 : sh_qtr);
                gr = gl_half; gg = glow4; gb_glow = gl_half;
            end
            2'b10: begin // Amber CRT
                rb = shade;
                gb = tex_accent ? shade  : sh_half;
                bb = tex_accent ? sh_qtr : 4'd0;
                gr = glow4; gg = glow4; gb_glow = gl_half;
            end
            default: begin // Ice / Fire
                rb = tex_accent ? shade   : sh_qtr;
                gb = tex_accent ? sh_half : shade;
                bb = tex_accent ? 4'd0    : shade;
                gr = glow4; gg = glow4; gb_glow = gl_half;
            end
        endcase
    end

    wire [3:0] r4 = sat_add4(rb, gr);
    wire [3:0] g4 = sat_add4(gb, gg);
    wire [3:0] b4 = sat_add4(bb, gb_glow);

    // -------------------------------------------------------------------------
    // 8. Ordered 4x4 Bayer Dithering (Full 640x480) & Glitch-Free VGA Output
    // -------------------------------------------------------------------------
    wire [3:0] bayer4 = {v_cnt[0] ^ h_cnt[0], v_cnt[0], v_cnt[1] ^ h_cnt[1], v_cnt[1]};

    wire [4:0] r_dith = {1'b0, r4} + {3'b000, bayer4[3:2]} + {4'b0000, bayer4[1] & (|r4[1:0])};
    wire [4:0] g_dith = {1'b0, g4} + {3'b000, bayer4[3:2]} + {4'b0000, bayer4[1] & (|g4[1:0])};
    wire [4:0] b_dith = {1'b0, b4} + {3'b000, bayer4[3:2]} + {4'b0000, bayer4[1] & (|b4[1:0])};

    wire [1:0] r_pre  = ui_in[4] ? (r_dith[4] ? 2'b11 : r_dith[3:2]) : r4[3:2];
    wire [1:0] g_pre  = ui_in[4] ? (g_dith[4] ? 2'b11 : g_dith[3:2]) : g4[3:2];
    wire [1:0] b_pre  = ui_in[4] ? (b_dith[4] ? 2'b11 : b_dith[3:2]) : b4[3:2];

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

    wire _unused = &{
        ena,
        uio_in,
        v_next[0],
        dy_abs_next_9[8],
        div_diff[8],
        abs_dx_9[8],
        xor_uv[3:0],
        p_sum[0],
        beat_env[0],
        bayer4[0],
        r_dith[1:0],
        g_dith[1:0],
        b_dith[1:0],
        1'b0
    };

endmodule

`default_nettype wire