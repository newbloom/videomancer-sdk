-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Todd Kleppinger
-- File: ripper.vhd - Ripper Program for Videomancer
-- License: GNU General Public License v3.0
-- https://github.com/newbloom/videomancer-sdk
--
-- This program is free software: you can redistribute it and/or modify
-- it under the terms of the GNU General Public License as published by
-- the Free Software Foundation, either version 3 of the License, or
-- (at your option) any later version.
--
-- This program is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program. If not, see <https://www.gnu.org/licenses/>.
--
-- Program Name:
--   Ripper
--
-- Overview:
--   A controllable HDMI / TMDS corruption emulation in the pixel domain.
--   Inspired by the BPMC HDK-01 raw HDMI output: the program alternates
--   clean frames with short glitch bursts, and each burst picks a family
--   (tear / data / freeze / roll) so the corruption keeps changing character.
--
--   The engine is a 512-sample ring store per channel group (Y and packed
--   UV), written with live pixels and re-read at a bent address.  A spatial
--   gate switches whole 16-pixel cells between live and bent video, which
--   reads as digital dropouts rather than a smooth ghost.  A 32 x 32 tile
--   map shifts, freezes or recolours 32 px x 32 line macroblocks.  Data
--   bursts corrupt individual channels (bit noise, inversion, posterize,
--   lane swap) to mimic broken TMDS lanes.  Freeze bursts hold the store and
--   slide the frozen window, like a frame-sync freeze on an analog mixer.
--   Roll bursts add a moving horizontal offset.
--
--   Stability sets burst rate and depth.  Each control scales by Stability,
--   so at Stability = 0 there are no bursts and the wet path equals the live
--   signal; Color and Key remain manual, deterministic controls.
--
-- Resources:
--   5 EBR  (512x10 Y store, 512x20 UV store, read/write ports)
--   1 EBR  (256x8 tile map)
--   2x lfsr16 (pixel-rate + line-rate)
--   3x interpolator_u (dry/wet mix)
--
-- Pipeline (16 clocks total, divisible by 4):
--   1 clk  : input registers + pixel counter
--   1 clk  : address computation (write + bent read) + write data
--   1 clk  : BRAM read latency
--   1 clk  : spatial live/bent cell gate
--   1 clk  : channel / data corruption + tile recolour
--   1 clk  : chroma rotation (8 discrete hue steps)
--   1 clk  : key alpha + aligned key data
--   1 clk  : key composite
--   3 clk  : alignment registers
--   4 clk  : interpolator_u dry/wet mix
--   1 clk  : output register
--   Total: 16 clocks (C_PROCESSING_DELAY_CLKS)
--
-- Parameters:
--   Pot 1  (registers_in(0))  : Stability  -- burst rate + depth
--   Pot 2  (registers_in(1))  : Tear       -- segment jitter + large jumps
--   Pot 3  (registers_in(2))  : Data       -- channel / bit corruption
--   Pot 4  (registers_in(3))  : Blocks     -- tile / line freeze density
--   Pot 5  (registers_in(4))  : Color      -- 8-step chroma rotation
--   Pot 6  (registers_in(5))  : Key        -- soft luma key threshold
--   Tog 7  (registers_in(6)(0)) : Freeze   -- stop writing the store
--   Tog 8  (registers_in(6)(1)) : Key BG   -- black / white
--   Tog 9  (registers_in(6)(2)) : Prism    -- offset chroma read address
--   Tog 10 (registers_in(6)(3)) : Memory   -- feed live / regenerate feedback
--   Tog 11 (registers_in(6)(4)) : Variation-- Blocks (tile cells) / Lines
--   Fader  (registers_in(7))  : Mix        -- dry/wet crossfade
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_timing_pkg.all;

architecture ripper of program_top is

    -- Total program_top latency.  Must equal the real data latency and be
    -- divisible by 4 for YUV422 chroma / Sync Out phase alignment.
    constant C_PROCESSING_DELAY_CLKS : integer := 16;
    -- Delay-chain index feeding the mix interpolator (data shown in cycle 11).
    constant C_DRY_TAP               : integer := 10;
    -- Delay-chain index feeding the output register (sampled at edge 16).
    constant C_SYNC_TAP              : integer := 14;

    -- 512-sample ring store (2^9)
    constant C_BUF_DEPTH : integer := 9;
    constant C_BUF_SIZE  : integer := 2 ** C_BUF_DEPTH;

    -- Neutral chroma
    constant C_CHROMA_MID : unsigned(C_VIDEO_DATA_WIDTH - 1 downto 0) :=
        to_unsigned(512, C_VIDEO_DATA_WIDTH);

    -- ========================================================================
    -- Register-mapped parameters
    -- ========================================================================
    signal s_stability   : unsigned(9 downto 0);
    signal s_tear        : unsigned(9 downto 0);
    signal s_data        : unsigned(9 downto 0);
    signal s_blocks      : unsigned(9 downto 0);
    signal s_color       : unsigned(9 downto 0);
    signal s_key_thresh  : unsigned(9 downto 0);
    signal s_mix_amount  : unsigned(9 downto 0);

    signal s_freeze      : std_logic;
    signal s_key_bg      : std_logic;  -- 0 = black, 1 = white
    signal s_prism       : std_logic;
    signal s_regen       : std_logic;
    signal s_variation   : std_logic;

    -- ========================================================================
    -- Derived (stability-scaled) parameters
    -- ========================================================================
    signal s_tear_eff     : unsigned(9 downto 0);
    signal s_data_eff     : unsigned(9 downto 0);
    signal s_blocks_eff   : unsigned(9 downto 0);

    -- ========================================================================
    -- Random sources
    -- ========================================================================
    signal s_lfsr_fast   : std_logic_vector(15 downto 0);
    signal s_lfsr_line   : std_logic_vector(15 downto 0);
    signal s_hsync_fall  : std_logic := '0';
    signal s_vsync_fall  : std_logic := '0';

    -- ========================================================================
    -- Burst engine: glitch windows separated by clean frames
    -- ========================================================================
    signal s_burst_len    : unsigned(3 downto 0) := (others => '0');
    signal s_cooldown     : unsigned(2 downto 0) := (others => '0');
    signal s_burst_active : std_logic := '0';
    signal s_burst_type   : unsigned(1 downto 0) := (others => '0');
    signal s_burst_int    : unsigned(9 downto 0) := (others => '0');
    signal s_roll_off     : signed(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Position counters / edges
    -- ========================================================================
    signal s_pix         : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_prev_avid   : std_logic := '0';
    signal s_prev_hsync_n: std_logic := '1';
    signal s_prev_vsync_n: std_logic := '1';
    signal s_line_cnt    : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Stage 0: input registers
    -- ========================================================================
    signal s_y0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_u0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_v0          : std_logic_vector(9 downto 0) := (others => '0');
    signal s_x0          : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_avid0       : std_logic := '0';

    -- ========================================================================
    -- Ring store
    -- ========================================================================
    type t_y_ram is array (0 to C_BUF_SIZE - 1) of std_logic_vector(9 downto 0);
    type t_uv_ram is array (0 to C_BUF_SIZE - 1) of std_logic_vector(19 downto 0);

    signal bram_y  : t_y_ram := (others => (others => '0'));
    signal bram_uv : t_uv_ram := (others => (9 => '1', 19 => '1', others => '0'));

    signal s_wr_addr    : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_wr_y       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_u       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_v       : std_logic_vector(9 downto 0) := (others => '0');
    signal s_wr_en      : std_logic := '0';

    signal s_rd_addr    : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_uv_rd_addr : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_seg0_off   : signed(10 downto 0) := (others => '0');
    signal s_seg1_off   : signed(10 downto 0) := (others => '0');
    signal s_fine_off   : signed(5 downto 0) := (others => '0');
    signal s_prism_off  : unsigned(C_BUF_DEPTH - 1 downto 0) := (others => '0');
    signal s_roll_en    : std_logic := '0';
    signal s_freeze_evt : std_logic := '0';

    -- Hold: s_hold_mask accumulates one random bit per line; it is latched
    -- into s_frame_hold at vsync so blocks/lines stay held for a whole frame.
    signal s_hold_mask  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_frame_hold : std_logic_vector(31 downto 0) := (others => '0');

    -- ========================================================================
    -- Tile map: 16 x 16 cells (32 px wide, 32 lines tall).  Each byte holds
    -- mode[7:6], signed shift offset[5:1] and seed[0].  Regenerated during
    -- vertical blanking, so macroblocks flicker from frame to frame.
    -- ========================================================================
    type t_tile_ram is array (0 to 255) of std_logic_vector(7 downto 0);
    signal tile_ram    : t_tile_ram := (others => (others => '0'));
    signal s_tile_data : std_logic_vector(7 downto 0) := (others => '0');
    signal s_tile_g    : std_logic_vector(7 downto 0) := (others => '0');
    signal s_fill_cnt  : unsigned(7 downto 0) := (others => '0');
    signal s_filling   : std_logic := '0';

    signal s_mem_y      : std_logic_vector(9 downto 0) := (others => '0');
    signal s_mem_uv     : std_logic_vector(19 downto 0) := (others => '0');

    -- Live path aligned to the BRAM read (both valid in cycle 3)
    signal s_live_y     : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live_u     : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live_v     : std_logic_vector(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Spatial live/bent gate (replaces the smooth damage crossfade)
    -- ========================================================================
    signal s_bend_sel : std_logic := '0';
    signal s_gate_y, s_gate_u, s_gate_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Channel / data-line corruption
    -- ========================================================================
    signal s_data_hit  : std_logic := '0';
    signal s_data_mode : unsigned(1 downto 0) := (others => '0');
    signal s_data_seed : unsigned(9 downto 0) := (others => '0');
    signal s_ch_en     : std_logic_vector(2 downto 0) := (others => '0');
    signal s_corr_y : std_logic_vector(9 downto 0) := (others => '0');
    signal s_corr_u : std_logic_vector(9 downto 0) := (others => '0');
    signal s_corr_v : std_logic_vector(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Chroma rotation (8 discrete hue steps, no multipliers)
    -- ========================================================================
    signal s_rot_y, s_rot_u, s_rot_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Keying
    -- ========================================================================
    signal s_key_y, s_key_u, s_key_v : unsigned(9 downto 0) := (others => '0');
    signal s_alpha                   : unsigned(4 downto 0) := (others => '0');
    signal s_comp_y, s_comp_u, s_comp_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Alignment registers and mix
    -- ========================================================================
    signal s_al1_y, s_al1_u, s_al1_v : unsigned(9 downto 0) := (others => '0');
    signal s_al2_y, s_al2_u, s_al2_v : unsigned(9 downto 0) := (others => '0');
    signal s_al3_y, s_al3_u, s_al3_v : unsigned(9 downto 0) := (others => '0');

    signal s_dry_y, s_dry_u, s_dry_v : unsigned(9 downto 0) := (others => '0');
    signal s_mix_y, s_mix_u, s_mix_v : unsigned(9 downto 0) := (others => '0');

    -- ========================================================================
    -- Delay chains
    -- ========================================================================
    type t_sync_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1) of std_logic;
    type t_data_delay is array (0 to C_PROCESSING_DELAY_CLKS - 1)
        of std_logic_vector(9 downto 0);

    signal s_dly_hsync : t_sync_delay := (others => '1');
    signal s_dly_vsync : t_sync_delay := (others => '1');
    signal s_dly_field : t_sync_delay := (others => '1');
    signal s_dly_avid  : t_sync_delay := (others => '0');
    signal s_dly_y     : t_data_delay := (others => (others => '0'));
    signal s_dly_u     : t_data_delay := (others => (others => '0'));
    signal s_dly_v     : t_data_delay := (others => (others => '0'));

    ------------------------------------------------------------------------
    -- Scale a knob by the Stability master (knob x master / 512, saturated).
    -- This gives each effect knob enough authority to be clearly visible
    -- while Stability still fades everything to bypass at 0.
    ------------------------------------------------------------------------
    function scale_eff(knob, master : unsigned(9 downto 0)) return unsigned is
        variable v : unsigned(19 downto 0);
    begin
        v := knob * master;
        v := shift_right(v, 9);
        if v > 1023 then
            return to_unsigned(1023, 10);
        end if;
        return v(9 downto 0);
    end function;

    ------------------------------------------------------------------------
    -- Tear offset for one line segment: centred jitter plus an optional
    -- large 1/8..1/2 store jump.  Different seeds give independent segments.
    ------------------------------------------------------------------------
    function tear_off(seed : std_logic_vector(15 downto 0);
                      amt  : unsigned(9 downto 0)) return signed is
        variable v_small : signed(10 downto 0);
        variable v_mag   : unsigned(8 downto 0);
        variable v_big   : signed(10 downto 0);
    begin
        v_small := resize(shift_right(
            (signed('0' & seed(8 downto 0)) - 256)
            * signed('0' & amt(9 downto 2)), 10), 11);

        v_mag := to_unsigned(48, 9) + resize(amt(9 downto 2), 9);
        if v_mag > 256 then
            v_mag := to_unsigned(256, 9);
        end if;

        if unsigned(seed(15 downto 6)) < resize(amt(9 downto 2), 10) then
            if seed(15) = '1' then
                v_big := resize(signed('0' & v_mag), 11);
            else
                v_big := -resize(signed('0' & v_mag), 11);
            end if;
        else
            v_big := (others => '0');
        end if;

        return v_small + v_big;
    end function;

    ------------------------------------------------------------------------
    -- Multiply a signed value by 3/4 without a multiplier.
    ------------------------------------------------------------------------
    function three_quarters(v : signed(12 downto 0)) return signed is
    begin
        return resize(shift_right(v, 1) + shift_right(v, 2), 13);
    end function;

    ------------------------------------------------------------------------
    -- Clamp a signed 13-bit value to 10-bit unsigned
    ------------------------------------------------------------------------
    function clamp_u10(v : signed(12 downto 0)) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;

begin

    -- ========================================================================
    -- Register Mapping
    -- ========================================================================
    s_stability  <= unsigned(registers_in(0));
    s_tear       <= unsigned(registers_in(1));
    s_data       <= unsigned(registers_in(2));
    s_blocks     <= unsigned(registers_in(3));
    s_color      <= unsigned(registers_in(4));
    s_key_thresh <= unsigned(registers_in(5));
    s_freeze     <= registers_in(6)(0);
    s_key_bg     <= registers_in(6)(1);
    s_prism      <= registers_in(6)(2);
    s_regen      <= registers_in(6)(3);
    s_variation  <= registers_in(6)(4);
    s_mix_amount <= unsigned(registers_in(7));

    -- ========================================================================
    -- Stability scaling: every stochastic depth is knob x stability / 512,
    -- so a knob can reach full magnitude at Stability = 100%.
    -- ========================================================================
    p_derive : process(clk)
    begin
        if rising_edge(clk) then
            s_tear_eff     <= scale_eff(s_tear, s_stability);
            s_data_eff     <= scale_eff(s_data, s_stability);
            s_blocks_eff   <= scale_eff(s_blocks, s_stability);
        end if;
    end process;

    -- ========================================================================
    -- Burst engine
    --   Stability sets the chance of a burst starting each frame.  A burst
    --   lasts 1..16 frames, then the output always returns to clean for a few
    --   frames.  Each burst picks a family: tear / data / freeze / roll.
    -- ========================================================================
    p_burst : process(clk)
        variable v_len : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if s_vsync_fall = '1' then
                if s_burst_len /= 0 then
                    s_burst_len <= s_burst_len - 1;
                    if s_burst_len = 1 then
                        s_cooldown <= to_unsigned(3, 3);  -- clean gap
                    end if;
                    if s_burst_type = "11" then
                        s_roll_off <= s_roll_off + 53;  -- rolling sync bar
                    end if;
                elsif s_cooldown /= 0 then
                    s_cooldown <= s_cooldown - 1;
                elsif unsigned(s_lfsr_fast(9 downto 0)) < s_stability then
                    -- Low Stability gets short bursts; high Stability gets
                    -- long ones, so the low end stays subtle.
                    if s_stability(9) = '0' then
                        v_len := resize(unsigned(s_lfsr_fast(2 downto 1)), 5) + 1;
                    else
                        v_len := resize(unsigned(s_lfsr_fast(4 downto 1)), 5) + 2;
                    end if;
                    s_burst_len  <= v_len(3 downto 0);
                    s_burst_type <= unsigned(s_lfsr_fast(6 downto 5));
                    s_burst_int  <= s_stability;
                    s_roll_off   <= signed(s_lfsr_fast(9 downto 0));
                end if;
            end if;

            if s_burst_len /= 0 then
                s_burst_active <= '1';
            else
                s_burst_active <= '0';
            end if;

            if s_burst_len /= 0 and s_burst_type = "11"
               and s_tear_eff /= 0 then
                s_roll_en <= '1';
            else
                s_roll_en <= '0';
            end if;

            if s_burst_len /= 0 and s_burst_type = "10"
               and s_blocks_eff /= 0 then
                s_freeze_evt <= '1';
            else
                s_freeze_evt <= '0';
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Random sources
    -- ========================================================================
    lfsr_fast_inst : entity work.lfsr16
        port map(clk => clk, enable => '1', seed => x"BEEF", load => '0',
                 q => s_lfsr_fast);

    lfsr_line_inst : entity work.lfsr16
        port map(clk => clk,
                 enable => s_hsync_fall and (not s_freeze),
                 seed => x"1234", load => '0',
                 q => s_lfsr_line);

    -- Prism drag: chroma read trails luma by a fixed amount plus Tear depth.
    s_prism_off <= to_unsigned(16, C_BUF_DEPTH)
                   + resize(shift_right(s_tear_eff, 4), C_BUF_DEPTH);

    -- ========================================================================
    -- Edge detection (HSYNC falling = start of a line)
    -- ========================================================================
    p_edges : process(clk)
        variable v_hs : std_logic;
        variable v_vs : std_logic;
    begin
        if rising_edge(clk) then
            v_hs := '0';
            v_vs := '0';
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                v_hs := '1';
            end if;
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                v_vs := '1';
            end if;

            s_prev_hsync_n <= data_in.hsync_n;
            s_prev_vsync_n <= data_in.vsync_n;
            s_hsync_fall <= v_hs;
            s_vsync_fall <= v_vs;

            if v_vs = '1' then
                s_line_cnt <= (others => '0');
            elsif v_hs = '1' then
                s_line_cnt <= s_line_cnt + 1;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Hold mask: one bit per 16-pixel block; set density follows Hold depth.
    -- A held block is not written, so its pixels persist and repeat.
    -- ========================================================================
    p_hold_mask : process(clk)
        variable v_bit : std_logic;
    begin
        if rising_edge(clk) then
            -- Freeze the accumulated random pattern for the coming frame, so
            -- held blocks/lines persist instead of changing every line.
            if s_vsync_fall = '1' then
                s_frame_hold <= s_hold_mask;
            end if;
            if s_hsync_fall = '1' then
                if unsigned(s_lfsr_line(9 downto 0)) < s_blocks_eff then
                    v_bit := '1';
                else
                    v_bit := '0';
                end if;
                s_hold_mask <= s_hold_mask(30 downto 0) & v_bit;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Tile map fill: regenerate all 256 cells during vertical blanking.
    -- Cells are only populated when the Blocks knob is up, so at 0 the map
    -- stays empty and macroblocking is off.
    -- ========================================================================
    p_tile_fill : process(clk)
        variable v_mode : std_logic_vector(1 downto 0);
        variable v_data : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_vsync_fall = '1' then
                s_filling  <= '1';
                s_fill_cnt <= (others => '0');
            elsif s_filling = '1' then
                if unsigned(s_lfsr_fast(9 downto 0)) < s_blocks_eff then
                    v_mode := s_lfsr_fast(11 downto 10);
                    if v_mode = "00" then
                        v_mode := "01";      -- no empty cells on a hit
                    end if;
                    v_data := v_mode & s_lfsr_fast(5 downto 1)
                              & s_lfsr_fast(0);
                else
                    v_data := (others => '0');
                end if;
                tile_ram(to_integer(s_fill_cnt)) <= v_data;

                if s_fill_cnt = 255 then
                    s_filling <= '0';
                else
                    s_fill_cnt <= s_fill_cnt + 1;
                end if;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Tile map read (1 clock).  s_tile_data trails the pixel by one cycle,
    -- which shifts cell boundaries by a pixel: invisible at 16 px cells.
    -- ========================================================================
    p_tile_read : process(clk)
    begin
        if rising_edge(clk) then
            s_tile_data <= tile_ram(
                to_integer(s_line_cnt(8 downto 5) & s_x0(8 downto 5)));
        end if;
    end process;

    -- ========================================================================
    -- Active-pixel counter (wraps modulo 512)
    -- ========================================================================
    p_pixel_count : process(clk)
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                if s_prev_avid = '0' then
                    s_pix <= (others => '0');
                else
                    s_pix <= s_pix + 1;
                end if;
            else
                s_pix <= (others => '0');
            end if;
            s_prev_avid <= data_in.avid;
        end if;
    end process;

    -- ========================================================================
    -- Stage 0: input registers
    -- ========================================================================
    p_input : process(clk)
    begin
        if rising_edge(clk) then
            s_y0    <= data_in.y;
            s_u0    <= data_in.u;
            s_v0    <= data_in.v;
            s_x0    <= s_pix;
            s_avid0 <= data_in.avid;
        end if;
    end process;

    -- ========================================================================
    -- Stage 1: write address / bent read address / write data
    --   Write:  addr = x (mod 512), inhibited by Freeze, freeze events or
    --           held blocks
    --   Read:   addr = x + segment tear + fine jitter + roll offset
    -- ========================================================================
    p_addr : process(clk)
        variable v_fine  : signed(11 downto 0);
        variable v_addr  : signed(12 downto 0);
        variable v_rd    : unsigned(C_BUF_DEPTH - 1 downto 0);
        variable v_held  : std_logic;
        variable v_amt   : unsigned(9 downto 0);
        variable v_seg   : signed(10 downto 0);
        variable v_roll  : signed(10 downto 0);
        variable v_tmode : std_logic_vector(1 downto 0);
        variable v_toff  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- Tear bursts boost the tear amount, but only if Tear is up.
            if s_burst_active = '1' and s_burst_type = "00"
               and s_tear_eff /= 0 then
                if s_tear_eff > s_burst_int then
                    v_amt := s_tear_eff;
                else
                    v_amt := s_burst_int;
                end if;
            else
                v_amt := s_tear_eff;
            end if;

            -- Two independent segment offsets, re-rolled at line start.
            if s_hsync_fall = '1' then
                s_seg0_off <= tear_off(s_lfsr_line, v_amt);
                s_seg1_off <= tear_off(
                    s_lfsr_line(6 downto 0) & s_lfsr_line(15 downto 7), v_amt);
            end if;

            -- Fine jitter: a new small offset every 16 pixels.
            if s_x0(3 downto 0) = "0000" then
                v_fine := (signed('0' & s_lfsr_fast(5 downto 0)) - 32)
                          * signed('0' & v_amt(9 downto 6));
                s_fine_off <= resize(shift_right(v_fine, 4), 6);
            end if;

            -- Tile map: mode 01 shifts a cell, mode 10 freezes it, mode 11
            -- recolours it in the data stage.
            v_tmode := s_tile_data(7 downto 6);
            v_toff  := resize(
                (resize(signed('0' & s_tile_data(5 downto 1)), 11)
                 - to_signed(16, 11)) * 8, 11);

            -- Hold: tile cells (Blocks mode) or whole lines (Lines mode) are
            -- not written and are read back at their own address.
            if s_variation = '1' then
                v_held := s_frame_hold(to_integer(s_line_cnt(4 downto 0)))
                          and s_burst_active;
            else
                v_held := '1' when v_tmode = "10" and s_burst_active = '1'
                               and s_blocks_eff /= 0 else '0';
            end if;

            -- Write side.  In Regen mode the store is rewritten from its own
            -- bent read, so the frame content recirculates and slowly smears
            -- instead of being refreshed by the live feed.
            s_wr_addr <= s_x0;
            if s_regen = '1' then
                -- Regen: leaky recirculation.  Each store cell keeps 7/8 of
                -- its bent-read content and takes 1/8 of the live pixel, so
                -- the frame drifts and blends without collapsing to static.
                s_wr_y <= std_logic_vector(unsigned(s_mem_y)
                          - shift_right(unsigned(s_mem_y), 3)
                          + shift_right(unsigned(s_y0), 3));
                s_wr_u <= std_logic_vector(unsigned(s_mem_uv(19 downto 10))
                          - shift_right(unsigned(s_mem_uv(19 downto 10)), 3)
                          + shift_right(unsigned(s_u0), 3));
                s_wr_v <= std_logic_vector(unsigned(s_mem_uv(9 downto 0))
                          - shift_right(unsigned(s_mem_uv(9 downto 0)), 3)
                          + shift_right(unsigned(s_v0), 3));
            else
                s_wr_y <= s_y0;
                s_wr_u <= s_u0;
                s_wr_v <= s_v0;
            end if;
            s_wr_en   <= s_avid0 and (not s_freeze) and (not s_freeze_evt)
                         and (not v_held);

            -- Read side
            v_seg := s_seg0_off;
            if s_x0(8) = '1' then
                v_seg := s_seg1_off;
            end if;

            v_roll := (others => '0');
            if s_roll_en = '1' then
                v_roll := resize(s_roll_off, 11);
            end if;

            if s_freeze_evt = '1' then
                -- Frame-sync freeze: hold the store content and slide the
                -- frozen window instead of dropping to black.
                v_addr := resize(signed('0' & s_x0), 13)
                          + resize(s_roll_off, 13);
                v_rd := unsigned(v_addr(C_BUF_DEPTH - 1 downto 0));
            elsif v_held = '1' then
                v_rd := s_x0;               -- frozen: read in place
            else
                v_addr := resize(signed('0' & s_x0), 13)
                          + resize(v_seg, 13)
                          + resize(s_fine_off, 13)
                          + resize(v_roll, 13);
                if s_variation = '0' and v_tmode = "01"
                   and s_burst_active = '1' then
                    v_addr := v_addr + resize(v_toff, 13);
                end if;
                v_rd := unsigned(v_addr(C_BUF_DEPTH - 1 downto 0));
            end if;
            s_rd_addr <= v_rd;

            if s_prism = '1' and v_held = '0' and s_freeze_evt = '0' then
                s_uv_rd_addr <= v_rd - s_prism_off;
            else
                s_uv_rd_addr <= v_rd;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Ring store read (1 clock) / write (same edge, simple dual port)
    -- ========================================================================
    p_bram_read : process(clk)
    begin
        if rising_edge(clk) then
            s_mem_y  <= bram_y(to_integer(s_rd_addr));
            s_mem_uv <= bram_uv(to_integer(s_uv_rd_addr));
        end if;
    end process;

    p_bram_write : process(clk)
    begin
        if rising_edge(clk) then
            if s_wr_en = '1' then
                bram_y(to_integer(s_wr_addr))  <= s_wr_y;
                bram_uv(to_integer(s_wr_addr)) <= s_wr_u & s_wr_v;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Live path delay to align with the BRAM read (both cycle 3)
    -- ========================================================================
    p_live_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_live_y <= s_wr_y;
            s_live_u <= s_wr_u;
            s_live_v <= s_wr_v;
        end if;
    end process;

    -- ========================================================================
    -- Spatial live/bent gate (1 clock).  Whole 16-pixel cells switch to the
    -- bent store, so mixing reads as digital dropout blocks, not a smooth
    -- ghost.  Outside a glitch burst the cell gate is closed: clean picture.
    -- ========================================================================
    p_gate : process(clk)
    begin
        if rising_edge(clk) then
            if s_x0(3 downto 0) = "0000" then
                if s_burst_active = '1'
                   and (s_tear_eff /= 0 or s_roll_en = '1'
                        or s_freeze_evt = '1' or s_blocks_eff /= 0)
                   and unsigned(s_lfsr_fast(9 downto 0)) < s_stability then
                    s_bend_sel <= '1';
                else
                    s_bend_sel <= '0';
                end if;
            end if;

            if s_bend_sel = '1' then
                s_gate_y <= unsigned(s_mem_y);
                s_gate_u <= unsigned(s_mem_uv(19 downto 10));
                s_gate_v <= unsigned(s_mem_uv(9 downto 0));
            else
                s_gate_y <= unsigned(s_live_y);
                s_gate_u <= unsigned(s_live_u);
                s_gate_v <= unsigned(s_live_v);
            end if;

            s_tile_g <= s_tile_data;
        end if;
    end process;

    -- ========================================================================
    -- Data-line corruption.  Every 16 pixels a block may be hit by a random
    -- operator on individual channels, mimicking corrupted TMDS lanes:
    -- bit noise, channel inversion, posterize, channel swap.
    -- ========================================================================
    p_data_ctl : process(clk)
        variable v_amt : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- Data bursts boost the amount, but only if Data is up.
            if s_burst_active = '1' and s_burst_type = "01"
               and s_data_eff /= 0 then
                if s_data_eff > s_burst_int then
                    v_amt := s_data_eff;
                else
                    v_amt := s_burst_int;
                end if;
            else
                v_amt := s_data_eff;
            end if;

            if s_x0(3 downto 0) = "0000" then
                if s_burst_active = '1' and
                   unsigned(s_lfsr_fast(9 downto 0)) < v_amt then
                    s_data_hit <= '1';
                else
                    s_data_hit <= '0';
                end if;
                s_data_mode <= unsigned(s_lfsr_fast(11 downto 10));
                s_data_seed <= unsigned(s_lfsr_fast(9 downto 0));
                s_ch_en     <= s_lfsr_fast(14 downto 12);
            end if;
        end if;
    end process;

    p_data : process(clk)
        variable v_y, v_u, v_v : unsigned(9 downto 0);
        variable v_mask : unsigned(9 downto 0);
        variable v_sh   : integer range 4 to 7;
    begin
        if rising_edge(clk) then
            v_y := s_gate_y;
            v_u := s_gate_u;
            v_v := s_gate_v;

            if s_data_hit = '1' then
                case s_data_mode is
                    when "00" =>
                        -- Bit noise
                        if s_ch_en(0) = '1' then v_y := v_y xor s_data_seed; end if;
                        if s_ch_en(1) = '1' then v_u := v_u xor s_data_seed; end if;
                        if s_ch_en(2) = '1' then v_v := v_v xor s_data_seed; end if;
                    when "01" =>
                        -- Channel inversion
                        if s_ch_en(0) = '1' then v_y := not v_y; end if;
                        if s_ch_en(1) = '1' then v_u := not v_u; end if;
                        if s_ch_en(2) = '1' then v_v := not v_v; end if;
                    when "10" =>
                        -- Posterize (4..7 bits kept)
                        v_sh := 4 + to_integer(s_data_seed(1 downto 0));
                        v_mask := not (shift_left(to_unsigned(1, 10), v_sh) - 1);
                        if s_ch_en(0) = '1' then v_y := v_y and v_mask; end if;
                        if s_ch_en(1) = '1' then v_u := v_u and v_mask; end if;
                        if s_ch_en(2) = '1' then v_v := v_v and v_mask; end if;
                    when others =>
                        -- Lane swap
                        if s_ch_en(0) = '1' then
                            v_y := s_gate_u;
                            v_u := s_gate_y;
                        end if;
                        if s_ch_en(2) = '1' then
                            v_v := s_gate_u;
                        end if;
                end case;
            end if;

            -- Tile recolour cells: negative blocks or a luma/chroma swap.
            if s_tile_g(7 downto 6) = "11" and s_burst_active = '1' then
                if s_tile_g(0) = '0' then
                    v_y := not v_y;
                    v_u := not v_u;
                    v_v := not v_v;
                else
                    v_y := s_gate_u;
                    v_u := s_gate_y;
                    v_v := not s_gate_v;
                end if;
            end if;

            s_corr_y <= std_logic_vector(v_y);
            s_corr_u <= std_logic_vector(v_u);
            s_corr_v <= std_logic_vector(v_v);
        end if;
    end process;

    -- ========================================================================
    -- Chroma rotation: 8 discrete hue steps using swaps and 3/4 scaling.
    -- ========================================================================
    p_color : process(clk)
        variable cu, cv : signed(12 downto 0);
        variable v_sum  : signed(12 downto 0);
        variable v_dif  : signed(12 downto 0);
        variable ru, rv : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            cu := resize(signed('0' & s_corr_u), 13) - to_signed(512, 13);
            cv := resize(signed('0' & s_corr_v), 13) - to_signed(512, 13);
            v_sum := cu + cv;
            v_dif := cu - cv;

            case s_color(9 downto 7) is
                when "000" => ru := cu; rv := cv;
                when "001" => ru := three_quarters(v_dif);
                              rv := three_quarters(v_sum);
                when "010" => ru := -cv; rv := cu;
                when "011" => ru := -three_quarters(v_sum);
                              rv := three_quarters(v_dif);
                when "100" => ru := -cu; rv := -cv;
                when "101" => ru := -three_quarters(v_dif);
                              rv := -three_quarters(v_sum);
                when "110" => ru := cv; rv := -cu;
                when others=> ru := three_quarters(v_sum);
                              rv := -three_quarters(v_dif);
            end case;

            s_rot_y <= unsigned(s_corr_y);
            s_rot_u <= clamp_u10(ru + 512);
            s_rot_v <= clamp_u10(rv + 512);
        end if;
    end process;

    -- ========================================================================
    -- Key alpha: 0 below threshold, ramps to 15 above it. Key = 0 disables
    -- the key entirely (alpha = 16 = fully wet).
    -- ========================================================================
    p_alpha : process(clk)
        variable v_diff : unsigned(9 downto 0);
        variable v_a    : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_key_y <= s_rot_y;
            s_key_u <= s_rot_u;
            s_key_v <= s_rot_v;

            if s_key_thresh = 0 then
                s_alpha <= to_unsigned(16, 5);
            else
                if s_rot_y <= s_key_thresh then
                    s_alpha <= (others => '0');
                else
                    v_diff := s_rot_y - s_key_thresh;
                    v_a := resize(shift_right(v_diff, 3), 5);
                    if v_a > 16 then
                        v_a := to_unsigned(16, 5);
                    end if;
                    s_alpha <= v_a;
                end if;
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Key composite over flat black or white background
    --   out = wet + (bg - wet) * (16 - alpha) / 16
    -- ========================================================================
    p_composite : process(clk)
        variable v_inv  : unsigned(4 downto 0);
        variable v_bg   : unsigned(9 downto 0);
        variable v_diff : signed(10 downto 0);
        variable v_prod : signed(16 downto 0);
        variable v_out  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_inv := to_unsigned(16, 5) - s_alpha;

            if s_key_bg = '0' then
                v_bg := to_unsigned(64, 10);
            else
                v_bg := to_unsigned(940, 10);
            end if;

            -- Luma
            v_diff := signed('0' & v_bg) - signed('0' & s_key_y);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_y), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_y <= clamp_u10(v_out);

            -- Chroma toward neutral
            v_diff := signed('0' & C_CHROMA_MID) - signed('0' & s_key_u);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_u), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_u <= clamp_u10(v_out);

            v_diff := signed('0' & C_CHROMA_MID) - signed('0' & s_key_v);
            v_prod := v_diff * signed('0' & v_inv);
            v_out  := resize(signed('0' & s_key_v), 13)
                      + resize(shift_right(v_prod, 4), 13);
            s_comp_v <= clamp_u10(v_out);
        end if;
    end process;

    -- ========================================================================
    -- Alignment registers (3 clocks)
    -- ========================================================================
    p_align : process(clk)
    begin
        if rising_edge(clk) then
            s_al1_y <= s_comp_y;
            s_al1_u <= s_comp_u;
            s_al1_v <= s_comp_v;
            s_al2_y <= s_al1_y;
            s_al2_u <= s_al1_u;
            s_al2_v <= s_al1_v;
            s_al3_y <= s_al2_y;
            s_al3_u <= s_al2_u;
            s_al3_v <= s_al2_v;
        end if;
    end process;

    -- ========================================================================
    -- Dry/wet mix (4 clocks)
    -- ========================================================================
    mix_y_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_y, b => s_al3_y,
                 t => s_mix_amount(9 downto 2), result => s_mix_y, valid => open);

    mix_u_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_u, b => s_al3_u,
                 t => s_mix_amount(9 downto 2), result => s_mix_u, valid => open);

    mix_v_inst : entity work.interpolator_u
        generic map(G_WIDTH => 10, G_FRAC_BITS => 8,
                    G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map(clk => clk, enable => '1',
                 a => s_dry_v, b => s_al3_v,
                 t => s_mix_amount(9 downto 2), result => s_mix_v, valid => open);

    -- Dry taps: combinational reads of the delay chains so the extra output
    -- register is not double-counted in the latency budget.
    s_dry_y <= unsigned(s_dly_y(C_DRY_TAP));
    s_dry_u <= unsigned(s_dly_u(C_DRY_TAP));
    s_dry_v <= unsigned(s_dly_v(C_DRY_TAP));

    -- ========================================================================
    -- Sync and dry delay chains (20 clocks)
    -- ========================================================================
    p_delay : process(clk)
    begin
        if rising_edge(clk) then
            for i in C_PROCESSING_DELAY_CLKS - 1 downto 1 loop
                s_dly_hsync(i) <= s_dly_hsync(i - 1);
                s_dly_vsync(i) <= s_dly_vsync(i - 1);
                s_dly_field(i) <= s_dly_field(i - 1);
                s_dly_avid(i)  <= s_dly_avid(i - 1);
                s_dly_y(i)     <= s_dly_y(i - 1);
                s_dly_u(i)     <= s_dly_u(i - 1);
                s_dly_v(i)     <= s_dly_v(i - 1);
            end loop;

            s_dly_hsync(0) <= data_in.hsync_n;
            s_dly_vsync(0) <= data_in.vsync_n;
            s_dly_field(0) <= data_in.field_n;
            s_dly_avid(0)  <= data_in.avid;
            s_dly_y(0)     <= data_in.y;
            s_dly_u(0)     <= data_in.u;
            s_dly_v(0)     <= data_in.v;
        end if;
    end process;

    -- ========================================================================
    -- Output register (20th clock)
    -- ========================================================================
    p_output : process(clk)
    begin
        if rising_edge(clk) then
            if s_dly_avid(C_SYNC_TAP) = '1' then
                data_out.y <= std_logic_vector(s_mix_y);
                data_out.u <= std_logic_vector(s_mix_u);
                data_out.v <= std_logic_vector(s_mix_v);
            else
                data_out.y <= std_logic_vector(to_unsigned(64, 10));
                data_out.u <= std_logic_vector(to_unsigned(512, 10));
                data_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;

            data_out.avid    <= s_dly_avid(C_SYNC_TAP);
            data_out.hsync_n <= s_dly_hsync(C_SYNC_TAP);
            data_out.vsync_n <= s_dly_vsync(C_SYNC_TAP);
            data_out.field_n <= s_dly_field(C_SYNC_TAP);
        end if;
    end process;

end architecture ripper;
