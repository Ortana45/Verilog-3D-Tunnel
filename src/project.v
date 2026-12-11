`default_nettype none

// =============================================================================
// TinyTapeout 1x1 Tile (v5 Tapeout-Ready): 60 FPS 3D Tunnel + Bayer + Synth
// - 79 FFs total, zero SRAM, zero multipliers (*), zero dividers (/ or %)
// - Smooth 4-walled 3D perspective (H-Blank 1/dy + 1-adder CSD wall engine)
// - 3 modes + auto-cycle, 4 palettes, full 640x480 4x4 Bayer, figure-8 sway
// - Frame-synced Am-F-C-G arpeggio + zero-FF Bytebeat via 25 MHz DS-DAC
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

    // 2-bit channel scaler: 00->0, 01->x/4, 10->x/2, 11->x
    function [3:0] scale4;
        input [3:0] x;
        input [1:0] w;
        begin
            case (w)
                2'b00: scale4 = 4'd0;
                2'b01: scale4 = {2'b00, x[3:2]};
                2'b10: scale4 = {1'b0,  x[3:1]};
                2'b11: scale4 = x;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // 1. VGA Timing (640x480 @ 60 Hz, 800x525 total) & Frame Counter
    // -------------------------------------------------------------------------
    reg [9:0] h_cnt;
    reg [9:0] v_cnt;
    reg [8:0] frame_cnt;

    wire       h_last       = (h_cnt == 10'd799);
    wire       v_last       = (v_cnt == 10'd524);
    wire [9:0] v_next       = v_last ? 10'd0 : (v_cnt + 10'd1);
    wire       h_vis        = !(h_cnt[9] && (h_cnt[8] || h_cnt[7])); // h_cnt < 640
    wire       v_vis        = !(v_cnt[9] || (&v_cnt[8:5]));          // v_cnt < 480
    wire       video_active = h_vis && v_vis;
    wire       hsync        = ~((h_cnt[9:4] >= 6'd41) && (h_cnt[9:4] < 6'd47)); // 656..751
    wire       vsync        = ~(v_cnt[9:1] == 9'd245);                          // 490..491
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
    // 2. Zero-Adder Figure-8 Camera Sway (320x240 space)
    // -------------------------------------------------------------------------
    wire [5:0] tx = frame_cnt[6] ? ~frame_cnt[5:0] : frame_cnt[5:0]; // 0..63
    wire [4:0] ty = frame_cnt[5] ? ~frame_cnt[4:0] : frame_cnt[4:0]; // 0..31 (2x freq)
    wire [7:0] cx = ui_in[7] ? {2'b10,  tx} : 8'd160;                // 128..191
    wire [7:0] cy = ui_in[7] ? {3'b011, ty} : 8'd120;                // 96..127

    // -------------------------------------------------------------------------
    // 3. H-Blank Bit-Serial 1/dy Divider (8 cycles) & 13-bit u_acc Stepper
    // -------------------------------------------------------------------------
    wire [8:0] dy_s_9      = v_next[9:1] - {1'b0, cy};
    wire       dy_neg_next = dy_s_9[8];
    wire [7:0] dy_abs_next = dy_neg_next ? ~dy_s_9[7:0] : dy_s_9[7:0];

    reg  [7:0] dy_abs_reg;
    reg        dy_neg_reg;
    reg  [7:0] div_rem;
    reg  [7:0] inv_dy;  // floor(2048 / dy_div), dy_div >= 16 -> max 128
    reg [12:0] u_acc;   // 13-bit modular accumulator (mod 8192)

    wire [7:0] div_d     = (dy_abs_reg[7:4] == 4'd0) ? 8'd16 : dy_abs_reg;
    wire [8:0] div_trial = {div_rem, 1'b0};
    wire [9:0] div_sub   = {1'b0, div_trial} - {2'b00, div_d};
    wire       div_ge    = ~div_sub[9];

    wire h_init  = (h_cnt == 10'd640);
    wire div_run = (h_cnt[9:3] == 7'd81); // 648..655 (8-cycle restoring div)
    wire u_prep  = (h_cnt[9:3] == 7'd82); // 656..663 (8-cycle -cx * inv_dy)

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
    wire [12:0] u_rhs  = (u_prep && !cx_bit) ? 13'd0 : {5'b00000, inv_dy};
    wire [12:0] u_next = u_prep ? (u_lhs - u_rhs) : (u_lhs + u_rhs);

    always @(posedge clk) begin
        if (!rst_n) begin
            dy_abs_reg <= 8'd120;
            dy_neg_reg <= 1'b1;
            div_rem    <= 8'd0;
            inv_dy     <= 8'd17;
            u_acc      <= 13'd0;
        end else begin
            if (h_init) begin
                dy_abs_reg <= dy_abs_next;
                dy_neg_reg <= dy_neg_next;
                div_rem    <= 8'd8; // 2048 >> 8 for 8-cycle div (div_d >= 16)
                inv_dy     <= 8'd0;
                u_acc      <= 13'd0;
            end else begin
                if (div_run) begin
                    div_rem <= div_ge ? div_sub[7:0] : div_trial[7:0];
                    inv_dy  <= {inv_dy[6:0], div_ge};
                end
                if (u_prep || (h_vis && h_cnt[0])) begin
                    u_acc <= u_next;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Ultra-Slim 4-Walled Perspective (8x5 Recip + 1-Adder CSD Wall Engine)
    // -------------------------------------------------------------------------
    wire [8:0] dx_s_9  = h_cnt[9:1] - {1'b0, cx};
    wire [7:0] abs_dx  = dx_s_9[8] ? ~dx_s_9[7:0] : dx_s_9[7:0];
    wire       is_wall = (abs_dx > dy_abs_reg);

    reg [2:0] ex;
    reg [2:0] mx;
    reg [1:0] mx_lo;
    always @* begin
        if (abs_dx[7]) begin
            ex = 3'd7; mx = abs_dx[6:4]; mx_lo = abs_dx[3:2];
        end else if (abs_dx[6]) begin
            ex = 3'd6; mx = abs_dx[5:3]; mx_lo = abs_dx[2:1];
        end else if (abs_dx[5]) begin
            ex = 3'd5; mx = abs_dx[4:2]; mx_lo = abs_dx[1:0];
        end else if (abs_dx[4]) begin
            ex = 3'd4; mx = abs_dx[3:1]; mx_lo = {abs_dx[0], 1'b0};
        end else if (abs_dx[3]) begin
            ex = 3'd3; mx = abs_dx[2:0]; mx_lo = 2'd0;
        end else begin
            ex = 3'd2; mx = 3'd0;        mx_lo = 2'd0;
        end
    end

    // 8-entry x 5-bit mantissa reciprocal LUT: round(64 / (1 + mx/8)) - 32
    reg [4:0] recip5_lo;
    always @* begin
        case (mx)
            3'd0: recip5_lo = 5'd31;
            3'd1: recip5_lo = 5'd25;
            3'd2: recip5_lo = 5'd19;
            3'd3: recip5_lo = 5'd15;
            3'd4: recip5_lo = 5'd11;
            3'd5: recip5_lo = 5'd7;
            3'd6: recip5_lo = 5'd5;
            3'd7: recip5_lo = 5'd2;
        endcase
    end

    // Monotonic 5-bit linear interpolation (r_lo strictly 1..31 -> r_smooth 33..63)
    wire [2:0] r_interp = (mx[2:1] == 2'b00) ? {mx_lo, 1'b0}
                        : (mx >= 3'd5)       ? {2'b00, mx_lo[1]}
                                             : {1'b0, mx_lo};
    wire [4:0] r_lo     = recip5_lo - {2'd0, r_interp};
    wire [5:0] r_smooth = {1'b1, r_lo};

    reg [7:0] z_wall;
    reg [7:0] dy_s;
    always @* begin
        case (ex)
            3'd7:    begin z_wall = {2'b00, r_smooth};       dy_s = dy_abs_reg; end
            3'd6:    begin z_wall = {1'b0, r_smooth, 1'b0};  dy_s = {dy_abs_reg[6:0], 1'b0}; end
            3'd5:    begin z_wall = {r_smooth, 2'b00};       dy_s = {dy_abs_reg[5:0], 2'b00}; end
            3'd4:    begin z_wall = {r_smooth[4:0], 3'b000}; dy_s = {dy_abs_reg[4:0], 3'b000}; end
            3'd3:    begin z_wall = {r_smooth[3:0], 4'b0000};dy_s = {dy_abs_reg[3:0], 4'b0000}; end
            default: begin z_wall = 8'd0;                    dy_s = 8'd0; end
        endcase
    end

    // Single 8-bit CSD add/sub wall vertical projection + zero-adder 128 +/- mag
    reg       uw_sub;
    reg [7:0] uw_base;
    reg [7:0] uw_off;
    always @* begin
        case (r_lo[4:2])
            3'd0: begin uw_sub = 1'b0; uw_base = {1'b0, dy_s[7:1]}; uw_off = {5'd0, dy_s[7:5]}; end
            3'd1: begin uw_sub = 1'b0; uw_base = {1'b0, dy_s[7:1]}; uw_off = {4'd0, dy_s[7:4]}; end
            3'd2: begin uw_sub = 1'b0; uw_base = {1'b0, dy_s[7:1]}; uw_off = {3'd0, dy_s[7:3]}; end
            3'd3,
            3'd4: begin uw_sub = 1'b1; uw_base = dy_s;              uw_off = {2'd0, dy_s[7:2]}; end
            3'd5: begin uw_sub = 1'b1; uw_base = dy_s;              uw_off = {3'd0, dy_s[7:3]}; end
            3'd6: begin uw_sub = 1'b1; uw_base = dy_s;              uw_off = {4'd0, dy_s[7:4]}; end
            3'd7: begin uw_sub = 1'b1; uw_base = dy_s;              uw_off = {5'd0, dy_s[7:5]}; end
        endcase
    end
    wire [7:0] u_wall_raw = uw_sub ? (uw_base - uw_off) : (uw_base + uw_off);
    wire [6:0] u_wall_mag = u_wall_raw[7] ? 7'd127 : u_wall_raw[6:0];
    wire [7:0] u_wall_tex = dy_neg_reg ? {1'b0, ~u_wall_mag} : {1'b1, u_wall_mag};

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
    // 5. Ultra-Slim Audio Synth (12 FFs): Octave-Folded Arp + Bytebeat + DS-DAC
    // -------------------------------------------------------------------------
    wire arp_tick = (h_cnt == 10'd656) && (v_cnt[2:0] == 3'b000); // ~3.934 kHz

    reg [7:0] arp_phase;
    reg [2:0] dsdac_acc;
    reg       audio_out;

    wire [1:0] arp_step   = ui_in[5] ? frame_cnt[3:2] : frame_cnt[4:3];
    wire [1:0] chord_idx  = ui_in[5] ? frame_cnt[6:5] : frame_cnt[7:6];
    wire [3:0] beat_phase = ui_in[5] ? frame_cnt[3:0] : frame_cnt[4:1];
    wire [3:0] beat_env   = ~beat_phase;
    wire [1:0] arp_env    = ui_in[5] ? ~frame_cnt[1:0] : ~frame_cnt[2:1];

    // Octave-folded Am-F-C-G note LUT @ 3.934 kHz (step 3 = step 0 << 1)
    wire [1:0] lut_step = (arp_step == 2'b11) ? 2'b00 : arp_step;
    reg  [4:0] arp_b;
    always @* begin
        case ({chord_idx, lut_step})
            4'b00_00: arp_b = 5'd14; // A3
            4'b00_01: arp_b = 5'd17; // C4
            4'b00_10: arp_b = 5'd21; // E4
            4'b01_00: arp_b = 5'd11; // F3
            4'b01_01: arp_b = 5'd14; // A3
            4'b01_10: arp_b = 5'd17; // C4
            4'b10_00: arp_b = 5'd17; // C4
            4'b10_01: arp_b = 5'd21; // E4
            4'b10_10: arp_b = 5'd26; // G4
            4'b11_00: arp_b = 5'd13; // G3
            4'b11_01: arp_b = 5'd16; // B3
            default:  arp_b = 5'd19; // D4
        endcase
    end
    wire [5:0] arp_inc = (arp_step == 2'b11) ? {arp_b, 1'b0} : {1'b0, arp_b};

    wire [1:0] arp_v        = (arp_phase[7:6] == 2'b00) ? arp_env : 2'd0;
    wire [1:0] bb_v         = (v_cnt[6:5] & frame_cnt[1:0]) ^ (v_cnt[8:7] & chord_idx);
    wire [2:0] audio_sample = ui_in[6] ? 3'd0 : ({1'b0, arp_v} + {1'b0, bb_v});
    wire [3:0] dsdac_next   = {1'b0, dsdac_acc} + {1'b0, audio_sample};

    always @(posedge clk) begin
        if (!rst_n) begin
            arp_phase <= 8'd0;
            dsdac_acc <= 3'd0;
            audio_out <= 1'b0;
        end else begin
            if (arp_tick) begin
                arp_phase <= arp_phase + {2'b00, arp_inc};
            end
            dsdac_acc <= dsdac_next[2:0];
            audio_out <= ui_in[6] ? 1'b0 : dsdac_next[3];
        end
    end

    // -------------------------------------------------------------------------
    // 6. Procedural Textures, Inverse-Z Fog, Corner AO & Beat-Synced Core
    // -------------------------------------------------------------------------
    wire       m0_grid    = (u_tex[4:2] == 3'd0) || (v_tex[4:2] == 3'd0);
    wire       m0_check   = u_tex[5] ^ v_tex[5];
    wire [3:0] m0_luma    = m0_grid ? 4'd15 : (m0_check ? 4'd10 : 4'd5);
    wire       m0_accent  = m0_grid ? 1'b1  : (is_wall ? ~m0_check : 1'b0);

    wire [7:0] xor_uv     = u_tex ^ v_tex;
    wire [3:0] v_brick_hi = {v_tex[5] ^ u_tex[5], v_tex[4:2]};
    wire       m1_mortar  = (u_tex[4:2] == 3'd0) || (v_brick_hi == 4'd0);
    wire [3:0] m1_luma    = is_wall ? (m1_mortar ? 4'd15 : {1'b1, xor_uv[7:5]})
                                    : xor_uv[7:4];
    wire       m1_accent  = is_wall ? m1_mortar : (xor_uv[6] ^ xor_uv[5]);

    wire [4:0] p_ph       = v_tex[5:1] + u_tex[5:1];
    wire [3:0] p_tri      = p_ph[4] ? ~p_ph[3:0] : p_ph[3:0];
    wire       m2_ring    = (v_tex[5:2] == 4'd0);
    wire [3:0] m2_luma    = m2_ring ? 4'd15 : p_tri;
    wire       m2_accent  = (u_tex[5] ^ v_tex[5]) ^ m2_ring;

    reg [3:0] tex_luma;
    reg       tex_accent;
    always @* begin
        case (active_mode)
            2'b00:   begin tex_luma = m0_luma; tex_accent = m0_accent; end
            2'b01:   begin tex_luma = m1_luma; tex_accent = m1_accent; end
            default: begin tex_luma = m2_luma; tex_accent = m2_accent; end
        endcase
    end

    wire [7:0] dist_max  = is_wall ? abs_dx : dy_abs_reg;
    wire [3:0] bright4   = (|dist_max[7:6]) ? 4'd15 : dist_max[5:2];
    wire       corner_ao = (u_tex[7:3] == 5'd0) || (u_tex[7:3] == 5'd31);
    wire [3:0] luma_ao   = corner_ao ? {1'b0, tex_luma[3:1]} : tex_luma;
    wire [4:0] sh_sub    = {1'b0, luma_ao} - {1'b0, ~bright4};
    wire [3:0] shade     = sh_sub[4] ? 4'd0 : sh_sub[3:0];

    wire [4:0] core_rad  = {2'b01, beat_env[3:1]}; // 16..23
    wire [5:0] cd_sub    = {1'b0, core_rad} - {1'b0, dist_max[4:0]};
    wire       in_core   = (dist_max[7:5] == 3'd0) && !cd_sub[5];
    wire [3:0] glow4     = in_core ? (cd_sub[4] ? 4'd15 : cd_sub[3:0]) : 4'd0;
    wire [3:0] luma4     = shade | glow4;

    // -------------------------------------------------------------------------
    // 7. 2-Bit Weight 4-Palette Colorizer -> Internal RGB444
    // -------------------------------------------------------------------------
    reg [1:0] wr, wg, wb;
    always @* begin
        case (ui_in[3:2])
            2'b00: begin // Synthwave Magenta / Cyan
                wr = in_core ? 2'b11 : (tex_accent ? 2'b01 : (is_wall ? 2'b10 : 2'b11));
                wg = in_core ? 2'b10 : (tex_accent ? 2'b11 : 2'b01);
                wb = 2'b11;
            end
            2'b01: begin // Matrix Green
                wr = (in_core || tex_accent) ? 2'b10 : 2'b00;
                wg = 2'b11;
                wb = (in_core || tex_accent) ? 2'b10 : (is_wall ? 2'b00 : 2'b01);
            end
            2'b10: begin // Amber CRT
                wr = 2'b11;
                wg = (in_core || tex_accent) ? 2'b11 : 2'b10;
                wb = in_core ? 2'b10 : (tex_accent ? 2'b01 : 2'b00);
            end
            default: begin // Ice / Fire
                wr = (in_core || tex_accent) ? 2'b11 : 2'b01;
                wg = in_core ? 2'b11 : (tex_accent ? 2'b10 : 2'b11);
                wb = in_core ? 2'b10 : (tex_accent ? 2'b00 : 2'b11);
            end
        endcase
    end

    wire [3:0] r4 = scale4(luma4, wr);
    wire [3:0] g4 = scale4(luma4, wg);
    wire [3:0] b4 = scale4(luma4, wb);

    // -------------------------------------------------------------------------
    // 8. Ordered 4x4 Bayer Dithering (Full 640x480) & VGA Output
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
        div_sub[8],
        xor_uv[3:0],
        beat_env[0],
        1'b0
    };

endmodule

`default_nettype wire