`default_nettype none

// =============================================================================
// TinyTapeout 1x1 Tile (v4 Tapeout-Slim): 60 FPS 3D Tunnel + Bayer + Synth
// - 83 FFs total, zero SRAM, zero multipliers (*), zero dividers (/ or %)
// - Smooth 4-walled 3D perspective (H-Blank 1/dy + monotonic wall interp)
// - 3 modes + auto-cycle, 4 palettes, full 640x480 4x4 Bayer, figure-8 sway
// - Frame-synced Am-F-C-G arpeggio + zero-FF Bytebeat bass via 25MHz DS-DAC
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
    // 1. VGA Timing (640x480 @ 60 Hz, 800x525 total) & Frame Counter
    // -------------------------------------------------------------------------
    reg [9:0] h_cnt;
    reg [9:0] v_cnt;
    reg [8:0] frame_cnt;

    wire       h_last       = (h_cnt == 10'd799);
    wire       v_last       = (v_cnt == 10'd524);
    wire [9:0] v_next       = v_last ? 10'd0 : (v_cnt + 10'd1);
    wire       video_active = (h_cnt < 10'd640) && (v_cnt < 10'd480);
    wire       hsync        = ~((h_cnt >= 10'd656) && (h_cnt < 10'd752));
    wire       vsync        = ~((v_cnt >= 10'd490) && (v_cnt < 10'd492));
    wire       frame_tick   = (v_cnt == 10'd480) && (h_cnt == 10'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            h_cnt     <= 10'd0;
            v_cnt     <= 10'd0;
            frame_cnt <= 9'd0;
        end else begin
            if (h_last) begin
                h_cnt <= 10'd0;
                v_cnt <= v_next;
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end

            if (frame_tick) begin
                frame_cnt <= frame_cnt + 9'd1;
            end
        end
    end

    wire [7:0] scroll_z    = ui_in[5] ? {frame_cnt[5:0], 2'b00} : {frame_cnt[6:0], 1'b0};
    wire [1:0] auto_m      = (frame_cnt[8:7] == 2'b11) ? 2'b00 : frame_cnt[8:7];
    wire [1:0] active_mode = (ui_in[1:0] == 2'b11) ? auto_m : ui_in[1:0];

    // -------------------------------------------------------------------------
    // 2. Zero-LUT Figure-8 Camera Sway (320x240 space)
    // -------------------------------------------------------------------------
    wire [5:0] tx = frame_cnt[6] ? ~frame_cnt[5:0] : frame_cnt[5:0]; // 0..63
    wire [4:0] ty = frame_cnt[5] ? ~frame_cnt[4:0] : frame_cnt[4:0]; // 0..31 (2x freq)
    wire [7:0] cx = ui_in[7] ? {2'b10, tx} : 8'd160;                 // 128..191
    wire [7:0] cy = ui_in[7] ? (8'd104 + {3'b000, ty}) : 8'd120;     // 104..135

    // -------------------------------------------------------------------------
    // 3. H-Blank Bit-Serial 1/dy Divider (9 cycles) & 13-bit u_acc Stepper
    // -------------------------------------------------------------------------
    wire [8:0] y_next_9      = v_next[9:1];
    wire       dy_neg_next   = (y_next_9 < {1'b0, cy});
    wire [8:0] dy_abs_next_9 = dy_neg_next ? ({1'b0, cy} - y_next_9)
                                           : (y_next_9 - {1'b0, cy});
    wire [7:0] dy_abs_next   = dy_abs_next_9[7:0];

    reg  [7:0] dy_abs_reg;
    reg        dy_neg_reg;
    reg  [7:0] div_rem;
    reg  [8:0] inv_dy;  // floor(2048 / dy_div), dy_div >= 8 -> max 256
    reg [12:0] u_acc;   // 13-bit modular accumulator (mod 8192)

    wire [7:0] div_d     = (dy_abs_reg < 8'd8) ? 8'd8 : dy_abs_reg;
    wire [8:0] div_trial = {div_rem, 1'b0};
    wire       div_ge    = (div_trial >= {1'b0, div_d});
    wire [8:0] div_diff  = div_trial - {1'b0, div_d};

    wire div_run = (h_cnt >= 10'd641) && (h_cnt <= 10'd649); // 9-cycle restoring div
    wire u_prep  = (h_cnt >= 10'd656) && (h_cnt <= 10'd663); // 8-cycle -cx * inv_dy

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

    wire [12:0] u_lhs  = u_prep ? {u_acc[11:0], 1'b0} : u_acc;
    wire [12:0] u_rhs  = (u_prep && !cx_bit) ? 13'd0 : {4'b0000, inv_dy};
    wire [12:0] u_next = u_prep ? (u_lhs - u_rhs) : (u_lhs + u_rhs);

    always @(posedge clk) begin
        if (!rst_n) begin
            dy_abs_reg <= 8'd120;
            dy_neg_reg <= 1'b1;
            div_rem    <= 8'd0;
            inv_dy     <= 9'd17;
            u_acc      <= 13'd0;
        end else begin
            if (h_cnt == 10'd640) begin
                dy_abs_reg <= dy_abs_next;
                dy_neg_reg <= dy_neg_next;
                div_rem    <= 8'd4; // 2048 >> 9 for 9-cycle restoring div
                inv_dy     <= 9'd0;
            end else if (div_run) begin
                div_rem <= div_ge ? div_diff[7:0] : div_trial[7:0];
                inv_dy  <= {inv_dy[7:0], div_ge};
            end

            if (h_cnt == 10'd655) begin
                u_acc <= 13'd0;
            end else if (u_prep || ((h_cnt < 10'd640) && h_cnt[0])) begin
                u_acc <= u_next;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Slim 4-Walled Perspective Engine (Monotonic Wall Interp, Zero Mult)
    // -------------------------------------------------------------------------
    wire [8:0] x_pos    = h_cnt[9:1];
    wire       dx_neg   = (x_pos < {1'b0, cx});
    wire [8:0] abs_dx_9 = dx_neg ? ({1'b0, cx} - x_pos) : (x_pos - {1'b0, cx});
    wire [7:0] abs_dx   = abs_dx_9[7:0];
    wire       is_wall  = (abs_dx > dy_abs_reg);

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

    // Lower 6 bits of round(128 / (1 + mx/16)) - 64 (implicit MSB = 1 -> 66..127)
    reg [5:0] recip6_lo;
    always @* begin
        case (mx)
            4'd0:  recip6_lo = 6'd63;
            4'd1:  recip6_lo = 6'd56;
            4'd2:  recip6_lo = 6'd50;
            4'd3:  recip6_lo = 6'd44;
            4'd4:  recip6_lo = 6'd38;
            4'd5:  recip6_lo = 6'd34;
            4'd6:  recip6_lo = 6'd29;
            4'd7:  recip6_lo = 6'd25;
            4'd8:  recip6_lo = 6'd21;
            4'd9:  recip6_lo = 6'd18;
            4'd10: recip6_lo = 6'd15;
            4'd11: recip6_lo = 6'd12;
            4'd12: recip6_lo = 6'd9;
            4'd13: recip6_lo = 6'd7;
            4'd14: recip6_lo = 6'd4;
            4'd15: recip6_lo = 6'd2;
        endcase
    end

    // Monotonic 6-bit linear interpolation (r_lo strictly 1..63 -> r_smooth 65..127)
    wire [2:0] r_interp = (mx[3:2] == 2'b00) ? {mx_lo, 1'b0}
                        : (mx[3:2] == 2'b11) ? {2'b00, mx_lo[1]}
                                             : {1'b0, mx_lo};
    wire [5:0] r_lo     = recip6_lo - {3'd0, r_interp};
    wire [6:0] r_smooth = {1'b1, r_lo};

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

    // Compact 3-tap shift-add wall projection + zero-adder symmetric 128 +/- mag
    wire [6:0] uw_a       = (r_lo[5] ? {1'b0, dy_s[7:2]} : 7'd0)
                          + (r_lo[4] ? {2'b00, dy_s[7:3]} : 7'd0);
    wire [6:0] uw_b       = (r_lo[3] ? {3'b000, dy_s[7:4]} : 7'd0)
                          + {4'b0000, dy_s[7:5]};
    wire [7:0] u_wall_raw = {1'b0, dy_s[7:1]} + {1'b0, uw_a} + {1'b0, uw_b};
    wire [6:0] u_wall_mag = u_wall_raw[7] ? 7'd127 : u_wall_raw[6:0];
    wire [7:0] u_wall_tex = dy_neg_reg ? {1'b0, ~u_wall_mag} : {1'b1, u_wall_mag};

    // Floor/Ceiling u_fc_tex from modular 13-bit u_acc (clamped at +/-2048)
    reg [7:0] u_fc_tex;
    always @* begin
        case (u_acc[12:11])
            2'b01:   u_fc_tex = 8'd255;
            2'b10:   u_fc_tex = 8'd0;
            default: u_fc_tex = {~u_acc[12], u_acc[10:4]};
        endcase
    end

    wire [7:0] u_tex   = is_wall ? u_wall_tex : u_fc_tex;
    wire [7:0] z_depth = is_wall ? z_wall     : {inv_dy[5:0], 2'b00};
    wire [7:0] v_tex   = z_depth + scroll_z;

    // -------------------------------------------------------------------------
    // 5. Ultra-Slim Audio Synth (15 FFs total): Arp + Zero-FF Bytebeat + DS-DAC
    // -------------------------------------------------------------------------
    wire arp_tick = (h_cnt == 10'd656) && (v_cnt[1:0] == 2'b00); // ~7.867 kHz

    reg [9:0] arp_phase;
    reg [3:0] dsdac_acc;
    reg       audio_out;

    wire [1:0] arp_step   = ui_in[5] ? frame_cnt[3:2] : frame_cnt[4:3];
    wire [1:0] chord_idx  = ui_in[5] ? frame_cnt[6:5] : frame_cnt[7:6];
    wire [3:0] beat_phase = ui_in[5] ? frame_cnt[3:0] : frame_cnt[4:1];
    wire [3:0] beat_env   = ~beat_phase;
    wire [2:0] arp_env    = ui_in[5] ? ~{frame_cnt[1:0], 1'b0} : ~frame_cnt[2:0];

    // 16-entry Am-F-C-G Arpeggio Note LUT @ 7.867 kHz (10-bit phase)
    reg [6:0] arp_inc;
    always @* begin
        case ({chord_idx, arp_step})
            4'b00_00: arp_inc = 7'd29; // A3
            4'b00_01: arp_inc = 7'd34; // C4
            4'b00_10: arp_inc = 7'd43; // E4
            4'b00_11: arp_inc = 7'd57; // A4
            4'b01_00: arp_inc = 7'd23; // F3
            4'b01_01: arp_inc = 7'd29; // A3
            4'b01_10: arp_inc = 7'd34; // C4
            4'b01_11: arp_inc = 7'd45; // F4
            4'b10_00: arp_inc = 7'd34; // C4
            4'b10_01: arp_inc = 7'd43; // E4
            4'b10_10: arp_inc = 7'd51; // G4
            4'b10_11: arp_inc = 7'd68; // C5
            4'b11_00: arp_inc = 7'd26; // G3
            4'b11_01: arp_inc = 7'd32; // B3
            4'b11_10: arp_inc = 7'd38; // D4
            4'b11_11: arp_inc = 7'd51; // G4
        endcase
    end

    // Zero-FF Bytebeat sub-bass/groove derived from {frame_cnt, v_cnt}
    wire [2:0] arp_v        = (arp_phase[9:8] == 2'b00) ? arp_env : 3'd0;
    wire [2:0] bb_v         = (v_cnt[6:4] & frame_cnt[2:0])
                            ^ ({v_cnt[8:7], frame_cnt[0]} & {1'b1, chord_idx});
    wire [3:0] audio_sample = ui_in[6] ? 4'd0 : ({1'b0, arp_v} + {1'b0, bb_v});
    wire [4:0] dsdac_next   = {1'b0, dsdac_acc} + {1'b0, audio_sample};

    always @(posedge clk) begin
        if (!rst_n) begin
            arp_phase <= 10'd0;
            dsdac_acc <= 4'd0;
            audio_out <= 1'b0;
        end else begin
            if (arp_tick) begin
                arp_phase <= arp_phase + {3'd0, arp_inc};
            end
            dsdac_acc <= dsdac_next[3:0];
            audio_out <= ui_in[6] ? 1'b0 : dsdac_next[4];
        end
    end

    // -------------------------------------------------------------------------
    // 6. Procedural Textures, Inverse-Z Fog, Corner AO & Beat-Synced Core
    // -------------------------------------------------------------------------
    // Mode 00: Neon Grid + Checkerboard (NOR-gate grid lines)
    wire       m0_grid   = (u_tex[4:2] == 3'd0) || (v_tex[4:2] == 3'd0);
    wire       m0_check  = u_tex[5] ^ v_tex[5];
    wire [3:0] m0_luma   = m0_grid ? 4'd15 : (m0_check ? 4'd10 : 4'd5);
    wire       m0_accent = m0_grid ? 1'b1  : (is_wall ? ~m0_check : 1'b0);

    // Mode 01: Cyber Brick (Walls) + XOR Tunnel (Floor/Ceiling)
    wire [7:0] xor_uv    = u_tex ^ v_tex;
    wire [5:0] v_brick   = {v_tex[5] ^ u_tex[5], v_tex[4:0]};
    wire       m1_mortar = (u_tex[4:2] == 3'd0) || (v_brick[5:2] == 4'd0);
    wire [3:0] m1_luma   = is_wall ? (m1_mortar ? 4'd15 : {1'b1, xor_uv[7:5]})
                                   : xor_uv[7:4];
    wire       m1_accent = is_wall ? m1_mortar : (xor_uv[6] ^ xor_uv[5]);

    // Mode 10: Spiral Plasma Warp Rings (single 5-bit adder)
    wire [4:0] p_ph      = v_tex[5:1] + u_tex[5:1];
    wire [3:0] p_tri     = p_ph[4] ? ~p_ph[3:0] : p_ph[3:0];
    wire       m2_ring   = (v_tex[5:2] == 4'd0);
    wire [3:0] m2_luma   = m2_ring ? 4'd15 : p_tri;
    wire       m2_accent = (u_tex[5] ^ v_tex[5]) ^ m2_ring;

    reg [3:0] tex_luma;
    reg       tex_accent;
    always @* begin
        case (active_mode)
            2'b00:   begin tex_luma = m0_luma; tex_accent = m0_accent; end
            2'b01:   begin tex_luma = m1_luma; tex_accent = m1_accent; end
            default: begin tex_luma = m2_luma; tex_accent = m2_accent; end
        endcase
    end

    // Inverse-Z distance fog, corner AO, and beat-synced horizon core
    wire [7:0] dist_max  = is_wall ? abs_dx : dy_abs_reg;
    wire [3:0] bright4   = (|dist_max[7:6]) ? 4'd15 : dist_max[5:2];
    wire       corner_ao = (u_tex[7:3] == 5'd0) || (u_tex[7:3] == 5'd31);
    wire [3:0] luma_ao   = corner_ao ? {1'b0, tex_luma[3:1]} : tex_luma;
    wire [3:0] fog_att   = ~bright4;
    wire [3:0] shade     = (luma_ao > fog_att) ? (luma_ao - fog_att) : 4'd0;

    wire [4:0] core_rad  = {2'b01, beat_env[3:1]}; // 16..23 (zero adder)
    wire       in_core   = (dist_max[7:5] == 3'd0) && (dist_max[4:0] < core_rad);
    wire [4:0] core_diff = core_rad - dist_max[4:0];
    wire [3:0] glow4     = in_core ? (core_diff[4] ? 4'd15 : core_diff[3:0]) : 4'd0;

    // Merge tunnel shade and horizon core glow before colorizer (zero adders)
    wire [3:0] luma4     = shade | glow4;
    wire [3:0] lu_half   = {1'b0, luma4[3:1]};
    wire [3:0] lu_qtr    = {2'b00, luma4[3:2]};

    // -------------------------------------------------------------------------
    // 7. Ultra-Compact 4-Palette Colorizer -> Internal RGB444
    // -------------------------------------------------------------------------
    reg [3:0] r4, g4, b4;
    always @* begin
        case (ui_in[3:2])
            2'b00: begin // Synthwave Magenta / Cyan + Pink-White Core
                r4 = in_core ? luma4   : (tex_accent ? lu_qtr : (is_wall ? lu_half : luma4));
                g4 = in_core ? lu_half : (tex_accent ? luma4  : lu_qtr);
                b4 = luma4;
            end
            2'b01: begin // Matrix Phosphor Green
                r4 = (in_core || tex_accent) ? lu_half : 4'd0;
                g4 = luma4;
                b4 = (in_core || tex_accent) ? lu_half : (is_wall ? 4'd0 : lu_qtr);
            end
            2'b10: begin // Amber CRT
                r4 = luma4;
                g4 = (in_core || tex_accent) ? luma4  : lu_half;
                b4 = in_core ? lu_half : (tex_accent ? lu_qtr : 4'd0);
            end
            default: begin // Ice / Fire
                r4 = (in_core || tex_accent) ? luma4   : lu_qtr;
                g4 = in_core ? luma4 : (tex_accent ? lu_half : luma4);
                b4 = in_core ? lu_half : (tex_accent ? 4'd0 : luma4);
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // 8. Ultra-Lean 4x4 Ordered Bayer Dithering (Full 640x480) & VGA Output
    // -------------------------------------------------------------------------
    wire [3:0] bayer4 = {v_cnt[0] ^ h_cnt[0], v_cnt[0], v_cnt[1] ^ h_cnt[1], v_cnt[1]};

    wire r_inc = ui_in[4] && ({r4[1:0], r4[1:0]} > bayer4) && (r4[3:2] != 2'b11);
    wire g_inc = ui_in[4] && ({g4[1:0], g4[1:0]} > bayer4) && (g4[3:2] != 2'b11);
    wire b_inc = ui_in[4] && ({b4[1:0], b4[1:0]} > bayer4) && (b4[3:2] != 2'b11);

    wire [1:0] r_out = video_active ? (r4[3:2] + {1'b0, r_inc}) : 2'b00;
    wire [1:0] g_out = video_active ? (g4[3:2] + {1'b0, g_inc}) : 2'b00;
    wire [1:0] b_out = video_active ? (b4[3:2] + {1'b0, b_inc}) : 2'b00;

    // -------------------------------------------------------------------------
    // 9. Exact TinyTapeout Pin Mapping & Lint Tie-Off
    // -------------------------------------------------------------------------
    assign uo_out  = {hsync, b_out[0], g_out[0], r_out[0], vsync, b_out[1], g_out[1], r_out[1]};
    assign uio_oe  = 8'b1000_0000;
    assign uio_out = {audio_out, 7'b000_0000};

    wire _unused = &{
        ena,
        uio_in,
        dy_abs_next_9[8],
        div_diff[8],
        abs_dx_9[8],
        xor_uv[3:0],
        beat_env[0],
        1'b0
    };

endmodule

`default_nettype wire